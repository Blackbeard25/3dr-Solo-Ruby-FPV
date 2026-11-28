#include "rcoutput.h"
#include "dsm.h"
#include "inputs.h"
#include "buttonmanager.h"
#include "crsf.h"

uint16_t RcOutput::channels[RcOutput::NUM_CHANNELS];
bool RcOutput::extReportEnabled;
volatile bool RcOutput::extReportPending;

void RcOutput::init()
{
    for (unsigned i = 0; i < NUM_CHANNELS; ++i) {
        channels[i] = 1000;
    }
    extReportEnabled = false;
    extReportPending = false;

#if ARTOO_CRSF_OUT
    Crsf::instance.init();
#endif
}

uint32_t RcOutput::capabilities()
{
    uint32_t caps = CapRcChannelsExt | CapButtonSlipFix;
#if ARTOO_CRSF_OUT
    caps |= CapCrsfOut;
#endif
    return caps;
}

void RcOutput::buildChannels()
{
    Dsm::instance.update();
    const uint16_t *dsm = Dsm::instance.values();
    for (unsigned i = 0; i < Dsm::CHANNEL_COUNT; ++i) {
        channels[i] = dsm[i];
    }

    static const Io::ButtonID buttonMap[NUM_CHANNELS - Dsm::CHANNEL_COUNT] = {
        Io::ButtonA,
        Io::ButtonB,
        Io::ButtonLoiter,
        Io::ButtonPreset1,
        Io::ButtonPreset2,
        Io::ButtonCameraClick,
        Io::ButtonFly,
        Io::ButtonRTL,
    };

    const uint16_t mask = ButtonManager::pressMask();
    for (unsigned i = 0; i < arraysize(buttonMap); ++i) {
        const bool pressed = mask & (1 << buttonMap[i]);
        channels[Dsm::CHANNEL_COUNT + i] = pressed ? 2000 : 1000;
    }
}

void RcOutput::fiftyHzWork()
{
    /*
     * Called from the 50Hz heartbeat task while the system is running.
     */

    if (!Inputs::isFlightControlValid()) {
        // emit nothing: let the receiver's failsafe take over
        return;
    }

    buildChannels();

#if ARTOO_CRSF_OUT
    Crsf::instance.sendRcChannels(channels, NUM_CHANNELS);
#endif

    if (extReportEnabled) {
        extReportPending = true;
    }
}

bool RcOutput::producePacket(HostProtocol::Packet &p)
{
    if (!extReportPending) {
        return false;
    }
    extReportPending = false;

    p.delimitSlip();
    p.appendSlip(HostProtocol::RcChannelsExt);
    p.appendSlip(channels, sizeof channels);
    p.delimitSlip();

    return true;
}
