#include "nano_math.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

bool Vector_IsFinite(NanoVector3 a)
{
    return isfinite(a.x) && isfinite(a.y) && isfinite(a.z);
}

NanoVector3 Vector_Add(NanoVector3 a, NanoVector3 b)
{
    return (NanoVector3){a.x + b.x, a.y + b.y, a.z + b.z};
}

NanoVector3 Vector_Subtract(NanoVector3 a, NanoVector3 b)
{
    return (NanoVector3){a.x - b.x, a.y - b.y, a.z - b.z};
}

NanoVector3 Vector_Scale(NanoVector3 a, float scale)
{
    return (NanoVector3){a.x * scale, a.y * scale, a.z * scale};
}

float Vector_Dot(NanoVector3 a, NanoVector3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

NanoVector3 Vector_Cross(NanoVector3 a, NanoVector3 b)
{
    return (NanoVector3){a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                         a.x * b.y - a.y * b.x};
}

float Vector_Norm(NanoVector3 a)
{
    return sqrtf(Vector_Dot(a, a));
}

NanoMatrix3 Matrix_FromCrossProduct(NanoVector3 a)
{
    return (NanoMatrix3){{{0.0f, -a.z, a.y}, {a.z, 0.0f, -a.x}, {-a.y, a.x, 0.0f}}};
}

NanoVector3 Matrix_MultiplyVector(const NanoMatrix3 *m, NanoVector3 a)
{
    if (!m) return (NanoVector3){NAN, NAN, NAN};
    return (NanoVector3){
        m->m[0][0]*a.x + m->m[0][1]*a.y + m->m[0][2]*a.z,
        m->m[1][0]*a.x + m->m[1][1]*a.y + m->m[1][2]*a.z,
        m->m[2][0]*a.x + m->m[2][1]*a.y + m->m[2][2]*a.z
    };
}

NanoMathResult Matrix_Solve(const NanoMatrix3 *m, NanoVector3 b, NanoVector3 *x)
{
    if (!m || !x || !Vector_IsFinite(b)) return NANO_MATH_INVALID;
    float a[3][4];
    const float rhs[] = {b.x, b.y, b.z};
    float scale = 0.0f;
    for (size_t i = 0; i < 3; ++i) {
        for (size_t j = 0; j < 3; ++j) {
            if (!isfinite(m->m[i][j])) return NANO_MATH_INVALID;
            a[i][j] = m->m[i][j];
            scale = fmaxf(scale, fabsf(a[i][j]));
        }
        a[i][3] = rhs[i];
    }
    for (size_t i = 0; i < 3; ++i) {
        size_t pivot = i;
        for (size_t j = i + 1; j < 3; ++j) {
            if (fabsf(a[j][i]) > fabsf(a[pivot][i])) pivot = j;
        }
        if (fabsf(a[pivot][i]) <= 3.0f * FLT_EPSILON * scale) return NANO_MATH_SINGULAR;
        for (size_t k = i; k < 4; ++k) {
            float tmp = a[i][k];
            a[i][k] = a[pivot][k];
            a[pivot][k] = tmp;
        }
        float divisor = a[i][i];
        for (size_t k = i; k < 4; ++k) a[i][k] /= divisor;
        for (size_t j = 0; j < 3; ++j) {
            if (j == i) continue;
            float multiplier = a[j][i];
            for (size_t k = i; k < 4; ++k) a[j][k] -= multiplier * a[i][k];
        }
    }
    NanoVector3 solution = {a[0][3], a[1][3], a[2][3]};
    if (!Vector_IsFinite(solution)) return NANO_MATH_INVALID;
    *x = solution;
    return NANO_MATH_OK;
}

NanoQuaternion Quaternion_Multiply(NanoQuaternion a, NanoQuaternion b)
{
    return (NanoQuaternion){
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w
    };
}

NanoQuaternion Quaternion_Conjugate(NanoQuaternion q)
{
    return (NanoQuaternion){q.w, -q.x, -q.y, -q.z};
}

static float Quaternion_SquaredNorm(NanoQuaternion q)
{
    return q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z;
}

NanoMathResult Quaternion_Normalize(NanoQuaternion *q)
{
    if (!q) return NANO_MATH_INVALID;
    float norm = sqrtf(Quaternion_SquaredNorm(*q));
    if (!isfinite(norm) || norm < FLT_EPSILON) return NANO_MATH_INVALID;
    float inv = 1.0f / norm;
    *q = (NanoQuaternion){q->w*inv, q->x*inv, q->y*inv, q->z*inv};
    return NANO_MATH_OK;
}

bool Quaternion_IsUnit(NanoQuaternion q)
{
    return fabsf(Quaternion_SquaredNorm(q) - 1.0f) < 1.0e-3f;
}

NanoQuaternion Quaternion_FromRotationVector(NanoVector3 delta_rad)
{
    float angle_sq = Vector_Dot(delta_rad, delta_rad);
    if (angle_sq < 1.0e-6f) {
        float scale = 0.5f - angle_sq/48.0f;
        return (NanoQuaternion){1.0f - angle_sq/8.0f, scale*delta_rad.x,
                                scale*delta_rad.y, scale*delta_rad.z};
    }
    float angle = sqrtf(angle_sq);
    float scale = sinf(0.5f * angle)/angle;
    return (NanoQuaternion){cosf(0.5f * angle), scale*delta_rad.x,
                            scale*delta_rad.y, scale*delta_rad.z};
}

NanoQuaternion Quaternion_FromEuler(NanoVector3 angles)
{
    float cx = cosf(0.5f*angles.x), sx = sinf(0.5f*angles.x);
    float cy = cosf(0.5f*angles.y), sy = sinf(0.5f*angles.y);
    float cz = cosf(0.5f*angles.z), sz = sinf(0.5f*angles.z);
    return (NanoQuaternion){cx*cy*cz + sx*sy*sz, sx*cy*cz - cx*sy*sz,
                            cx*sy*cz + sx*cy*sz, cx*cy*sz - sx*sy*cz};
}

NanoVector3 Quaternion_ToEuler(NanoQuaternion q)
{
    float sin_pitch = 2.0f*(q.w*q.y - q.z*q.x);
    return (NanoVector3){
        atan2f(2.0f*(q.w*q.x + q.y*q.z), 1.0f - 2.0f*(q.x*q.x + q.y*q.y)),
        asinf(fminf(1.0f, fmaxf(-1.0f, sin_pitch))),
        atan2f(2.0f*(q.w*q.z + q.x*q.y), 1.0f - 2.0f*(q.y*q.y + q.z*q.z))
    };
}

NanoVector3 Quaternion_Rotate(NanoQuaternion q, NanoVector3 a)
{
    NanoVector3 v = {q.x, q.y, q.z};
    NanoVector3 t = Vector_Scale(Vector_Cross(v, a), 2.0f);
    return Vector_Add(a, Vector_Add(Vector_Scale(t, q.w), Vector_Cross(v, t)));
}

NanoMatrix3 Quaternion_ToMatrix(NanoQuaternion q)
{
    return (NanoMatrix3){{
        {1.0f-2.0f*(q.y*q.y+q.z*q.z), 2.0f*(q.x*q.y-q.w*q.z), 2.0f*(q.x*q.z+q.w*q.y)},
        {2.0f*(q.x*q.y+q.w*q.z), 1.0f-2.0f*(q.x*q.x+q.z*q.z), 2.0f*(q.y*q.z-q.w*q.x)},
        {2.0f*(q.x*q.z-q.w*q.y), 2.0f*(q.y*q.z+q.w*q.x), 1.0f-2.0f*(q.x*q.x+q.y*q.y)}
    }};
}
