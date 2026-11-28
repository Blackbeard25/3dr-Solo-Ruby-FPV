#ifndef RCOUTPUT_H
#define RCOUTPUT_H

/*
 * RcOutput - RubyFPV / wfb-ng conversion extension.
 *
 * Builds a single 16 channel RC frame (PWM microseconds) from the
 * sticks, camera controls and buttons, and delivers it:
 *
 *   - to the host (Linux SBC) as HostProtocol::RcChannelsExt at 50Hz,
 *     once the host has opted in by sending RcChannelsExt{1}.
 *     Stock SoloLink never sends that, so it is unaffected.
 *
 *   - optionally (build with ARTOO_CRSF_OUT=1) straight out of UART4
 *     as CRSF, to an ExpressLRS / Crossfire TX module. This path does
 *     not depend on the Linux host at all.
 *
 * Channel map (1-based, identical for both outputs):
 *   1  throttle            (stock DSM ch1)
 *   2  roll                (stock DSM ch2)
 *   3  pitch               (stock DSM ch3)
 *   4  yaw                 (stock DSM ch4)
 *   5  stock DSM ch5       (constant 1000 in stock firmware)
 *   6  gimbal tilt target  (stock DSM ch6)
 *   7  pause-button toggle (stock DSM ch7, OpenSolo mod)
 *   8  gimbal tilt paddle  (stock DSM ch8)
 *   9  A button            1000 released / 2000 pressed
 *   10 B button
 *   11 Pause (loiter) button
 *   12 Preset 1 (left shoulder)
 *   13 Preset 2 (right shoulder)
 *   14 Camera click
 *   15 Fly button
 *   16 RTL (home) button
 *
 * When the flight sticks are reporting invalid values, nothing is
 * emitted on either path (same policy as stock DSM output) so that the
 * receiving side's RC failsafe engages.
 */

#include "hostprotocol.h"

class RcOutput
{
public:
    static const unsigned NUM_CHANNELS = 16;

    // capability bits reported in HostProtocol::HostExtCaps
    enum Caps {
        CapRcChannelsExt    = (1 << 0),
        CapCrsfOut          = (1 << 1),
        CapButtonSlipFix    = (1 << 2),
    };

    static void init();
    static void fiftyHzWork();

    static bool producePacket(HostProtocol::Packet &p);
    static void setExtReportEnabled(bool en) {
        extReportEnabled = en;
    }

    static uint32_t capabilities();

    static const uint16_t *values() {
        return channels;
    }

private:
    static void buildChannels();

    static uint16_t channels[NUM_CHANNELS];
    static bool extReportEnabled;
    static volatile bool extReportPending;
};

#endif // RCOUTPUT_H
