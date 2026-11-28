#ifndef CRSF_H
#define CRSF_H

/*
 * Minimal CRSF (Crossfire / ExpressLRS) transmitter output.
 *
 * Only compiled when ARTOO_CRSF_OUT=1 (make CRSF_OUT=1).
 *
 * Hardware: UART4, TX = PC10 (RX = PC11 reserved for future telemetry).
 * These pins are not used by the stock artoo DVT board design, but you
 * MUST verify on your PCB that PC10 is reachable (pad / via / MCU pin
 * 111 on the LQFP144 STM32F103ZC) before relying on this.
 *
 * Default is single-wire half duplex (HDSEL), which is what the JR-bay
 * "S.Port/CRSF" pin of ELRS and Crossfire modules expects. The line is
 * open drain: a pull-up (most modules have one internally; otherwise
 * ~4.7k to 3.3V) is required. Build with ARTOO_CRSF_FULL_DUPLEX=1 to use
 * a regular push-pull TX line instead (e.g. for modules with separate
 * RX/TX pads).
 */

#include "stm32/usart.h"
#include <stdint.h>

#ifndef ARTOO_CRSF_OUT
#define ARTOO_CRSF_OUT 0
#endif

#ifndef ARTOO_CRSF_BAUD
#define ARTOO_CRSF_BAUD 400000      // ELRS default; Crossfire uses 400000 too
#endif

#ifndef ARTOO_CRSF_FULL_DUPLEX
#define ARTOO_CRSF_FULL_DUPLEX 0
#endif

class Crsf
{
public:
    static const uint8_t ADDR_MODULE        = 0xEE;   // handset -> TX module
    static const uint8_t TYPE_RC_CHANNELS   = 0x16;
    static const unsigned RC_PAYLOAD_LEN    = 22;     // 16 ch * 11 bit
    static const unsigned RC_FRAME_LEN      = RC_PAYLOAD_LEN + 4;

    Crsf() : uart(&UART4, onTxComplete), txBusy(false), frame() {}

    static Crsf instance;

    void init();
    void sendRcChannels(const uint16_t *pwm, unsigned count);

    // helpers shared with the host-side unit tests (pure functions)
    static uint8_t crc8(const uint8_t *data, unsigned len);
    static uint16_t pwmToCrsf(uint16_t us);
    static unsigned packRcFrame(uint8_t *out, const uint16_t *pwm, unsigned count);

private:
    static void onTxComplete();

    Usart uart;
    volatile bool txBusy;
    uint8_t frame[RC_FRAME_LEN];
};

#endif // CRSF_H
