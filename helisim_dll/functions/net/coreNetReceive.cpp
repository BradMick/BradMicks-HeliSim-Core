/* ----------------------------------------------------------------------------
Function: coreNetReceive

Description:
    Takes the owner's packet into this machine's copy of the aircraft, so the
    crew station shows it and a change of owner carries on from it.

    A packet from a pack or a Core whose lists differ, or one cut short, is
    left alone whole.

Parameters:
    heli   - The helicopter [Heli]
    packet - coreNetSend's
    length - Its length, bytes [Number]

Returns:
    It was taken [Boolean]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/net/net.h"

bool coreNetReceive(int heli, const unsigned char* packet, int length) {
    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);
    if (!helicopter.configured || length <= 0) return false;

    bmkhs::NetBits net{.bytes = std::vector<std::uint8_t>(packet, packet + length), .reading = true};
    std::uint32_t layout = 0;
    net.bits(layout, 16);
    if (layout != helicopter.netLayout) return false;
    double sent = 0.0;
    net.whole(sent);

    //On a copy, so one cut short changes nothing
    bmkhs::Heli arrived = helicopter;
    bmkhs::netState(net, arrived);
    if (!net.intact) return false;
    arrived.netReceived = true;
    helicopter = std::move(arrived);
    return true;
}