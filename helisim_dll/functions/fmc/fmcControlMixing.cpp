/* ----------------------------------------------------------------------------
Function: fmcControlMixing

Description:
    Sums the aircraft's declared control mixes (ControlMixing) per rotor axis.

    A mix adds control travel to one axis from one control's position, through its
    table. A gated mix (electronic - an FCC, say) applies only while every gate holds;
    an ungated one is mechanical and always applies. An optional airspeed table scales
    it. A "pedal" source is the pilot's pedal over its trim, before any mix.

Parameters:
    heli - The helicopter [Heli]
    coll - The collective the rotor gets, pilot's and holds', 0..1 [Number]

Returns:
    Added travel, {pitch (+ fwd), roll (+ left), yaw (+ right pedal), collective (+ up)} [ControlMixing]
---------------------------------------------------------------------------- */
#include "functions/fmc/fmc.h"

#include "functions/core/core.h"

#include "functions/core/core.hpp"

namespace bmkhs {

ControlMixing fmcControlMixing(const Heli& heli, double coll) {
    ControlMixing out{};
    const double pedal = inputGetInterp(heli.input.pedalLeftRight, heli.fmc.forceTrimPosYaw);
    const double kts   = heli.state.vel2D * MPS_TO_KNOTS;   //the airspeed[] table is in knots

    for (const ControlMix& mix : heli.fmc.mixes) {
        if (!utilGateOpen(heli, mix.gate)) continue;
        double add = mathLinearInterp(mix.table, mix.fromPedal ? pedal : coll)[1];
        if (!mix.airspeed.empty()) add *= mathLinearInterp(mix.airspeed, kts)[1];
        out[mix.target] += add;
    }
    return out;
}

}