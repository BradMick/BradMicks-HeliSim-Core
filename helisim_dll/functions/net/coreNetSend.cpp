/* ----------------------------------------------------------------------------
Function: coreNetSend

Description:
    The aircraft's running state as one packet, for the machine that owns it to
    send the others. The sim's entry says when and carries it: Arma's as text in
    a published variable, DCS's as the bytes.

    Each packet is whole. A machine that joins late, or misses one, is right
    again with the next.

Parameters:
    heli     - The helicopter [Heli]
    buffer   - Filled with the packet
    capacity - Its room, bytes [Number]

Returns:
    The packet's length, bytes. 0 where it does not fit [Number]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/net/net.h"

#include <cstring>

int coreNetSend(int heli, unsigned char* buffer, int capacity) {
    bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);
    if (!helicopter.configured) return 0;

    bmkhs::NetBits net;
    std::uint32_t layout = helicopter.netLayout;
    net.bits(layout, 16);
    double sent = bmkhs::coreMission().missionTime;
    net.whole(sent);
    bmkhs::netState(net, helicopter);

    const int length = static_cast<int>(net.bytes.size());
    if (length > capacity) return 0;
    std::memcpy(buffer, net.bytes.data(), net.bytes.size());
    return length;
}