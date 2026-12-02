#include "ripple_profile.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#ifdef _WIN32
#include <windows.h>
#endif

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "ripple %d: %s\n", __LINE__, #expr); exit(1); } } while (0)
#define TWO_PI 6.28318530718f

typedef struct {
    RippleState state;
    RippleEstimate estimate;
    RippleConfig config;
    uint64_t now;
    uint32_t index, noise_state;
    float phase;
} TestStream;

static RippleResult Stream_Step(TestStream *stream, float hz, float amplitude, float noise, bool pulse)
{
    static const float carrier[] = {0.24f, 0.1f, -0.11f, -0.23f};
    stream->noise_state = 1664525u*stream->noise_state + 1013904223u;
    float white = 2.0f*(float)(stream->noise_state >> 8)/16777216.0f - 1.0f;
    float current = 0.55f + amplitude*sinf(stream->phase) + carrier[stream->index % 4] +
                    noise*white + (pulse ? 0.6f : 0.0f);
    RippleSample sample = {.sample_us = stream->now, .current_a = current,
                           .pwm_cycle = UINT32_MAX - 50u + stream->index/4, .valid = true};
    stream->phase += hz*1.0e-5f*TWO_PI;
    if (stream->phase >= TWO_PI) stream->phase -= TWO_PI;
    ++stream->index;
    stream->now += 10;
    return Ripple_Update(&stream->state, &stream->config, &sample, &stream->estimate);
}

static void Test_LockAndDelay(void)
{
    TestStream s = {.config = *RippleProfile_GetSimulation(), .now = 987654321000ull, .noise_state = 4};
    uint64_t start = s.now, first_valid = 0, previous = 0;
    unsigned reports = 0, fresh = 0;
    for (unsigned i = 0; i < 15000; ++i) {
        CHECK(Stream_Step(&s, 250, 0.09f, 0.01f, false) != RIPPLE_BAD_SAMPLE);
        if (s.estimate.ripple_valid && !first_valid) first_valid = s.now;
        if (i >= 10000 && i % 100 == 0) {
            ++reports;
            if (previous != s.estimate.sample_us) { ++fresh; previous = s.estimate.sample_us; }
        }
    }
    CHECK(s.estimate.ripple_valid && !s.estimate.valid && (s.estimate.flags & RIPPLE_FLAG_UNCALIBRATED));
    CHECK(fabsf(s.estimate.ripple_hz - 250) < 4 && s.estimate.confidence > 0.8f);
    CHECK(s.estimate.sample_us < s.now && s.now - s.estimate.sample_us < 5000);
    CHECK(first_valid - start < 60000 && first_valid - start > 20000 && fresh >= 12 && fresh <= 14);
    printf("250 Hz synthetic ripple: first lock %.2f ms, %u new crossings in %u reports at 1 kHz\n",
           (double)(first_valid-start)/1000.0, fresh, reports);
    Ripple_Reset(&s.state);
    s.config.pulses_per_revolution = 5;
    for (unsigned i = 0; i < 12000; ++i) Stream_Step(&s, 250, 0.09f, 0.01f, false);
    CHECK(s.estimate.valid && fabsf(s.estimate.omega_rad_s - 50*TWO_PI) < 5.0f);
    /* A lone ADC spike and gentle acceleration should preserve or recover the estimate. */
    for (unsigned i = 0; i < 16000; ++i) Stream_Step(&s, 250.0f + 0.004f*(float)i, 0.09f, 0.01f, i == 2500);
    CHECK(s.estimate.valid && fabsf(s.estimate.ripple_hz - 314.0f) < 12.0f);
    bool saw_harmonic = false;
    for (unsigned i = 0; i < 16000; ++i) {
        Stream_Step(&s, 628.0f, 0.09f, 0.005f, false);
        saw_harmonic |= (s.estimate.flags & RIPPLE_FLAG_HARMONIC) != 0;
    }
    CHECK(saw_harmonic && !s.estimate.valid);
    for (unsigned i = 0; i < 12000; ++i) Stream_Step(&s, 314, 0.09f, 0.01f, false);
    CHECK(s.estimate.valid && fabsf(s.estimate.ripple_hz - 314.0f) < 6);
    for (unsigned i = 0; i < 12000; ++i) Stream_Step(&s, 0, 0, 0, false);
    CHECK(!s.estimate.valid && !s.estimate.ripple_valid);
    CHECK(s.now - s.estimate.sample_us > s.config.timeout_us);
}

static void Test_AcquisitionFaults(void)
{
    TestStream s = {.config = *RippleProfile_GetSimulation(), .noise_state = 94};
    s.config.pulses_per_revolution = 3;
    for (int i = 0; i < 20000; ++i) {
        Stream_Step(&s, 0, 0, 0.06f, false);
        CHECK(!s.estimate.valid);
    }
    for (int i = 0; i < 10000; ++i) Stream_Step(&s, 500, 0.10f, 0.002f, false);
    CHECK(s.estimate.valid);
    s.now += 10; /* DMA lost a sample. */
    CHECK(Stream_Step(&s, 500, 0.10f, 0.002f, false) == RIPPLE_BAD_SAMPLE && !s.estimate.valid);
    for (int i = 0; i < 10000; ++i) Stream_Step(&s, 500, 0.10f, 0.002f, false);
    CHECK(s.estimate.valid);
    RippleSample bad = {.sample_us = s.now, .pwm_cycle = s.index/4, .current_a = NAN, .valid = true};
    CHECK(Ripple_Update(&s.state, &s.config, &bad, &s.estimate) == RIPPLE_BAD_SAMPLE && !s.estimate.valid);
    Ripple_Reset(&s.state);
    s.config.cycles_per_point = 25;
    CHECK(Ripple_Update(&s.state, &s.config, &bad, &s.estimate) == RIPPLE_INVALID_CONFIG);
    s.config = *RippleProfile_GetSimulation();
    s.config.pll_bandwidth_hz = NAN;
    CHECK(Ripple_Update(&s.state, &s.config, &bad, &s.estimate) == RIPPLE_INVALID_CONFIG);
    s.config = *RippleProfile_GetSimulation();
    s.config.harmonic_tolerance = 0.5f;
    CHECK(Ripple_Update(&s.state, &s.config, &bad, &s.estimate) == RIPPLE_INVALID_CONFIG);
}

static void Test_PllBandwidth(void)
{
    TestStream slow = {.config = *RippleProfile_GetSimulation()};
    TestStream fast = {.config = *RippleProfile_GetSimulation()};
    slow.config.pll_bandwidth_hz = 2.0f;
    fast.config.pll_bandwidth_hz = 30.0f;
    for (unsigned i = 0; i < 16000; ++i) {
        /* Modest 12% step remains inside the period gate. Compare 30 ms after the step. */
        float hz = i < 13000 ? 250.0f : 280.0f;
        Stream_Step(&slow, hz, 0.09f, 0, false);
        Stream_Step(&fast, hz, 0.09f, 0, false);
    }
    CHECK(slow.estimate.ripple_valid && fast.estimate.ripple_valid);
    CHECK(fabsf(fast.estimate.ripple_hz - 280.0f) < fabsf(slow.estimate.ripple_hz - 280.0f));
}

static double Benchmark_GetSeconds(void)
{
#ifdef _WIN32
    static LARGE_INTEGER frequency;
    LARGE_INTEGER now;
    if (!frequency.QuadPart) QueryPerformanceFrequency(&frequency);
    QueryPerformanceCounter(&now);
    return (double)now.QuadPart/(double)frequency.QuadPart;
#else
    struct timespec now;
    timespec_get(&now, TIME_UTC);
    return (double)now.tv_sec + 1e-9*(double)now.tv_nsec;
#endif
}

static int Benchmark_Compare(const void *a, const void *b)
{
    double lhs = *(const double *)a, rhs = *(const double *)b;
    return (lhs > rhs) - (lhs < rhs);
}

static void Test_FourChannelBlocks(void)
{
    enum { BLOCKS = 1000, SAMPLES = 100, CHANNELS = 4 };
    double duration[BLOCKS], total = 0.0;
    RippleState state[CHANNELS] = {0};
    RippleEstimate out[CHANNELS] = {0};
    RippleSample block[SAMPLES][CHANNELS];
    float phase[CHANNELS] = {0}, hz[] = {125,250,375,500};
    RippleConfig c = *RippleProfile_GetSimulation();
    c.pulses_per_revolution = 4;
    unsigned distinct[CHANNELS] = {0};
    uint64_t prev[CHANNELS] = {0};
    for (int n = 0; n < BLOCKS; ++n) {
        for (int i = 0; i < SAMPLES; ++i) {
            unsigned tick = (unsigned)(n*SAMPLES + i);
            for (int j = 0; j < CHANNELS; ++j) {
                block[i][j] = (RippleSample){.sample_us = 10u*tick, .pwm_cycle = tick/4,
                    .current_a = 0.4f + 0.12f*sinf(phase[j]) + ((tick%4 == 0) ? 0.2f : 0), .valid = true};
                phase[j] += TWO_PI*hz[j]*1.0e-5f;
                if (phase[j] >= TWO_PI) phase[j] -= TWO_PI;
            }
        }
        double before = Benchmark_GetSeconds();
        for (int i = 0; i < SAMPLES; ++i) {
            for (int j = 0; j < CHANNELS; ++j)
                Ripple_Update(&state[j], &c, &block[i][j], &out[j]);
        }
        duration[n] = (Benchmark_GetSeconds()-before)*1e6;
        total += duration[n];
        for (int j = 0; j < CHANNELS; ++j) {
            if (out[j].valid && out[j].sample_us != prev[j]) ++distinct[j];
            prev[j] = out[j].sample_us;
        }
    }
    qsort(duration, BLOCKS, sizeof(duration[0]), Benchmark_Compare);
    for (int j = 0; j < CHANNELS; ++j) {
        CHECK(out[j].valid && fabsf(out[j].ripple_hz-hz[j]) < 5);
        CHECK(distinct[j] > (unsigned)(0.8f*hz[j]) && distinct[j] < (unsigned)(1.05f*hz[j]));
    }
    printf("4 x 100 kS/s, 1 ms software blocks: mean %.2f us, median %.2f us, p99 %.2f us, max %.2f us; unique updates %u/%u/%u/%u in 1 s\n",
           total/BLOCKS, duration[BLOCKS/2], duration[99*BLOCKS/100-1], duration[BLOCKS-1],
           distinct[0], distinct[1], distinct[2], distinct[3]);
}

int main(void)
{
    Test_LockAndDelay();
    Test_AcquisitionFaults();
    Test_PllBandwidth();
    Test_FourChannelBlocks();
    return 0;
}
