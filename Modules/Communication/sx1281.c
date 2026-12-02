#include "sx1281.h"

enum
{
    SX_STANDBY = 0x80, SX_PACKET_TYPE = 0x8a, SX_GET_TYPE = 0x03, SX_RF_FREQ = 0x86,
    SX_MODULATION = 0x8b, SX_PACKET = 0x8c, SX_WRITE_REG = 0x18, SX_TX_PARAMS = 0x8e,
    SX_BUFFER_BASE = 0x8f, SX_IRQ_MAP = 0x8d, SX_GET_IRQ = 0x15, SX_CLEAR_IRQ = 0x97,
    SX_SET_RX = 0x82, SX_SET_TX = 0x83, SX_PACKET_STATUS = 0x1d, SX_BUFFER_STATUS = 0x17,
    SX_READ_BUFFER = 0x1b, SX_WRITE_BUFFER = 0x1a, SX_FLRC_TYPE = 0x03,
    SX_IRQ_TX = 0x01, SX_IRQ_RX = 0x02, SX_IRQ_CRC = 0x40, SX_IRQ_TIMEOUT = 0x4000
};

static Sx1281Result Sx1281_Transfer(Sx1281 *radio, const uint8_t *cmd, size_t cmd_size,
                                    const uint8_t *tx, uint8_t *rx, size_t n)
{
    Sx1281Result result = radio->bus.wait_ready(radio->bus.context, radio->config.busy_timeout_us);
    if (result == SX1281_OK)
        result = radio->bus.transfer(radio->bus.context, cmd, cmd_size, tx, rx, n);
    if (result != SX1281_OK) radio->state = SX1281_OFF;
    return result;
}

static Sx1281Result Sx1281_Command(Sx1281 *radio, uint8_t op, const uint8_t *args, size_t n)
{
    return Sx1281_Transfer(radio, &op, 1U, args, NULL, n);
}

static Sx1281Result Sx1281_ReadCommand(Sx1281 *radio, uint8_t op, uint8_t *dst, size_t n)
{
    uint8_t cmd[] = {op, 0U};
    return Sx1281_Transfer(radio, cmd, sizeof(cmd), NULL, dst, n);
}

static Sx1281Result Sx1281_SetLength(Sx1281 *radio, uint8_t length)
{
    /* 32-bit AGC preamble, sync1, variable length, 2-byte FLRC CRC, whitening off. */
    uint8_t args[] = {0x70U, 4U, 0x10U, 0x20U, length, 0x10U, 8U};
    return Sx1281_Command(radio, SX_PACKET, args, sizeof(args));
}

static Sx1281Result Sx1281_SetTimedMode(Sx1281 *radio, uint8_t op, uint16_t ms)
{
    uint8_t timeout[] = {2U, (uint8_t)(ms >> 8), (uint8_t)ms}; /* 1 ms time base */
    Sx1281Result result = Sx1281_Command(radio, op, timeout, sizeof(timeout));
    if (result == SX1281_OK) radio->state = op == SX_SET_RX ? SX1281_RX : SX1281_TX;
    return result;
}

static Sx1281Result Sx1281_EnterRx(Sx1281 *radio)
{
    Sx1281Result result = Sx1281_SetLength(radio, PROTOCOL_FRAME_MAX);
    if (result != SX1281_OK) return result;
    return Sx1281_SetTimedMode(radio, SX_SET_RX, radio->config.rx_timeout_ms);
}

Sx1281Result Sx1281_StartFlrc(Sx1281 *radio, const Sx1281Bus *bus, const Sx1281Config *cfg)
{
    if (!radio || !bus || !cfg || !bus->reset || !bus->wait_ready || !bus->transfer ||
        !cfg->busy_timeout_us || !cfg->rx_timeout_ms || cfg->rx_timeout_ms == UINT16_MAX ||
        !cfg->tx_timeout_ms || cfg->tx_timeout_ms == UINT16_MAX ||
        cfg->frequency_hz < 2400000000U || cfg->frequency_hz > 2483500000U ||
        cfg->power_dbm < -18 || cfg->power_dbm > 13 ||
        (cfg->sync_word >> 16) == 0x8c38U || (cfg->sync_word >> 16) == 0x630eU)
        return SX1281_ARGUMENT;
    *radio = (Sx1281){.bus = *bus, .config = *cfg};
    uint32_t rf = (uint32_t)(((uint64_t)cfg->frequency_hz << 18) / 52000000U);
    const uint8_t standby[] = {0}, type[] = {SX_FLRC_TYPE};
    const uint8_t freq[] = {(uint8_t)(rf >> 16), (uint8_t)(rf >> 8), (uint8_t)rf};
    const uint8_t modulation[] = {0x45U, 0U, 0x10U}; /* 1.3 Mb/s, 1.2 MHz, CR 1/2, BT 1 */
    const uint8_t power[] = {(uint8_t)(cfg->power_dbm + 18), 0xe0U};
    const uint8_t bases[] = {0, 128};
    const uint8_t irq_map[] = {0x40, 0x43, 0x40, 0x43, 0, 0, 0, 0};
    const uint8_t sync[] = {0x09, 0xcf, (uint8_t)(cfg->sync_word >> 24), (uint8_t)(cfg->sync_word >> 16),
                            (uint8_t)(cfg->sync_word >> 8), (uint8_t)cfg->sync_word};
    const uint8_t clear[] = {0xff, 0xff};
    const struct {uint8_t op; const uint8_t *data; size_t n;} setup[] = {
        {SX_STANDBY, standby, sizeof(standby)}, {SX_PACKET_TYPE, type, sizeof(type)},
        {SX_RF_FREQ, freq, sizeof(freq)}, {SX_MODULATION, modulation, sizeof(modulation)},
        {SX_WRITE_REG, sync, sizeof(sync)}, {SX_TX_PARAMS, power, sizeof(power)},
        {SX_BUFFER_BASE, bases, sizeof(bases)}, {SX_IRQ_MAP, irq_map, sizeof(irq_map)},
        {SX_CLEAR_IRQ, clear, sizeof(clear)}
    };
    Sx1281Result result = bus->reset(bus->context);
    if (result != SX1281_OK) return result;
    for (size_t i = 0; i < sizeof(setup) / sizeof(setup[0]); ++i)
    {
        result = Sx1281_Command(radio, setup[i].op, setup[i].data, setup[i].n);
        if (result != SX1281_OK) return result;
    }
    uint8_t actual;
    result = Sx1281_ReadCommand(radio, SX_GET_TYPE, &actual, 1);
    if (result != SX1281_OK) return result;
    if (actual != SX_FLRC_TYPE) return SX1281_IO;
    return Sx1281_EnterRx(radio);
}

Sx1281Result Sx1281_SendReply(Sx1281 *radio, ProtocolReplySlot *slot, uint32_t now_us,
                             uint32_t worst_case_tx_us, const uint8_t *data, size_t length)
{
    if (!radio || !slot || !data || length < PROTOCOL_FRAME_OVERHEAD || length > PROTOCOL_FRAME_MAX)
        return SX1281_ARGUMENT;
    if (radio->state != SX1281_RX) return SX1281_STATE;
    if (Protocol_ClaimReplySlot(slot, now_us, worst_case_tx_us) != PROTOCOL_OK) return SX1281_WINDOW;
    const uint8_t standby[] = {0};
    Sx1281Result result = Sx1281_Command(radio, SX_STANDBY, standby, sizeof(standby));
    if (result != SX1281_OK) return result;
    /* Do not overtake an incoming frame whose DIO interrupt has not been serviced. */
    uint8_t irq[2];
    result = Sx1281_ReadCommand(radio, SX_GET_IRQ, irq, sizeof(irq));
    if (result != SX1281_OK) return result;
    if (irq[0] || irq[1]) return SX1281_WINDOW;
    const uint8_t write[] = {SX_WRITE_BUFFER, 0};
    result = Sx1281_Transfer(radio, write, sizeof(write), data, NULL, length);
    if (result != SX1281_OK) return result;
    result = Sx1281_SetLength(radio, (uint8_t)length);
    if (result != SX1281_OK) return result;
    return Sx1281_SetTimedMode(radio, SX_SET_TX, radio->config.tx_timeout_ms);
}

Sx1281Result Sx1281_ServiceIrq(Sx1281 *radio, Sx1281Packet *packet)
{
    if (!radio || !packet) return SX1281_ARGUMENT;
    packet->length = 0;
    if (radio->state == SX1281_OFF) return SX1281_STATE;
    uint8_t flags[2];
    Sx1281Result result = Sx1281_ReadCommand(radio, SX_GET_IRQ, flags, sizeof(flags));
    if (result != SX1281_OK) return result;
    uint16_t irq = (uint16_t)(((uint16_t)flags[0] << 8) | flags[1]);
    if (!irq) return SX1281_EMPTY;
    result = Sx1281_Command(radio, SX_CLEAR_IRQ, flags, sizeof(flags));
    if (result != SX1281_OK) return result;
    Sx1281Result event = SX1281_EMPTY;
    if (irq & SX_IRQ_TIMEOUT)
    {
        ++radio->timeouts;
        event = SX1281_TIMEOUT;
    }
    else if (irq & SX_IRQ_CRC)
    {
        ++radio->crc_errors;
        event = SX1281_BAD_PACKET;
    }
    else if ((irq & SX_IRQ_RX) && radio->state == SX1281_RX)
    {
        uint8_t status[5], buffer[2];
        result = Sx1281_ReadCommand(radio, SX_PACKET_STATUS, status, sizeof(status));
        if (result != SX1281_OK) return result;
        result = Sx1281_ReadCommand(radio, SX_BUFFER_STATUS, buffer, sizeof(buffer));
        if (result != SX1281_OK) return result;
        if ((status[2] & 0x78U) || buffer[0] < PROTOCOL_FRAME_OVERHEAD || buffer[0] > PROTOCOL_FRAME_MAX)
        {
            if (status[2] & 0x10U) ++radio->crc_errors;
            ++radio->bad_packets;
            event = SX1281_BAD_PACKET;
        }
        else
        {
            const uint8_t cmd[] = {SX_READ_BUFFER, buffer[1], 0};
            result = Sx1281_Transfer(radio, cmd, sizeof(cmd), NULL, packet->data, buffer[0]);
            if (result != SX1281_OK) return result;
            packet->length = buffer[0];
            packet->rssi_half_dbm = -(int16_t)status[1];
            ++radio->rx_packets;
            event = SX1281_OK;
        }
    }
    else if ((irq & SX_IRQ_TX) && radio->state == SX1281_TX)
    {
        ++radio->tx_packets;
        event = SX1281_OK;
    }
    result = Sx1281_EnterRx(radio);
    if (result != SX1281_OK)
    {
        packet->length = 0;
        return result;
    }
    return event;
}
