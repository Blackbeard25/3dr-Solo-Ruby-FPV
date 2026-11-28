#include "crsf.h"

#if ARTOO_CRSF_OUT

#include "stm32/gpio.h"
#include "stm32/vectors.h"
#include "machine.h"

Crsf Crsf::instance;

void Crsf::init()
{
    GPIOPin tx(&GPIOC, 10);
    GPIOPin rx(&GPIOC, 11);

    uart.init(rx, tx, ARTOO_CRSF_BAUD, true);

    // we never consume RX: don't let RX DMA requests / RXNE interrupts
    // fire (the UART4 IRQ is left disabled in the NVIC as well)
    UART4.CR3 &= ~(1 << 6);         // DMAR
    UART4.CR1 &= ~(1 << 5);         // RXNEIE

#if !ARTOO_CRSF_FULL_DUPLEX
    // half duplex requires LINEN, CLKEN, SCEN and IREN cleared
    UART4.CR1 &= ~(1 << 13);        // UE off while reconfiguring
    UART4.CR2 &= ~((1 << 14) | (1 << 11));
    UART4.CR3 &= ~((1 << 5) | (1 << 1));
    UART4.CR3 |= (1 << 3);          // HDSEL
    UART4.CR1 |= (1 << 13);
    tx.setControl(GPIOPin::OUT_ALT_OPEN_50MHZ);
#endif

    NVIC.irqEnable(IVT.DMA2_Channel4_5);
    txBusy = false;
}

void Crsf::onTxComplete()
{
    instance.txBusy = false;
}

void Crsf::sendRcChannels(const uint16_t *pwm, unsigned count)
{
    if (txBusy) {
        // previous frame still on the wire (should never happen at
        // 50Hz / 400kbaud: a frame takes ~0.65ms). skip this one.
        return;
    }

    packRcFrame(frame, pwm, count);
    txBusy = true;
    uart.writeDma(frame, sizeof frame);
}

#endif // ARTOO_CRSF_OUT

/*
 * Pure helpers below are always compiled so they can be unit tested
 * on the host (see firmware/tests/).
 */

uint8_t Crsf::crc8(const uint8_t *data, unsigned len)
{
    // CRC-8/DVB-S2, poly 0xD5, init 0
    uint8_t crc = 0;
    while (len--) {
        crc ^= *data++;
        for (unsigned i = 0; i < 8; ++i) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t Crsf::pwmToCrsf(uint16_t us)
{
    // CRSF: 172 = 988us, 992 = 1500us, 1811 = 2012us (1 tick = 0.625us)
    int v = (((int)us - 1500) * 8) / 5 + 992;
    if (v < 172) {
        v = 172;
    }
    if (v > 1811) {
        v = 1811;
    }
    return (uint16_t)v;
}

unsigned Crsf::packRcFrame(uint8_t *out, const uint16_t *pwm, unsigned count)
{
    out[0] = ADDR_MODULE;
    out[1] = RC_PAYLOAD_LEN + 2;    // type + payload + crc
    out[2] = TYPE_RC_CHANNELS;

    uint8_t *payload = &out[3];
    for (unsigned i = 0; i < RC_PAYLOAD_LEN; ++i) {
        payload[i] = 0;
    }

    // 16 channels, 11 bits each, little endian bit packing
    unsigned bitpos = 0;
    for (unsigned ch = 0; ch < 16; ++ch) {
        uint32_t v = pwmToCrsf(ch < count ? pwm[ch] : 1500);
        for (unsigned b = 0; b < 11; ++b, ++bitpos) {
            if (v & (1u << b)) {
                payload[bitpos >> 3] |= (uint8_t)(1u << (bitpos & 7));
            }
        }
    }

    out[3 + RC_PAYLOAD_LEN] = crc8(&out[2], RC_PAYLOAD_LEN + 1);
    return RC_FRAME_LEN;
}
