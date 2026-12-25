/* ----------------------------------------------------------------------------
Function: fuelTransferAux

Description:
    Transfers fuel from the auxiliary tanks into the internal tanks they feed,
    and zeroes any station whose tank is no longer fitted.

    Tanks with no prerequisite run first, so an inner tank empties before the
    outer one behind it, and the outer feeds through the inner.

Parameters:
    heli  - The helicopter [Heli]
    frame - The frame's fuel, its tanks' masses changed in place [FuelFrame]

Returns:
    Presence per aux tank [Array]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/fuel/fuel.hpp"

namespace bmkhs {

std::vector<bool> fuelTransferAux(const Heli& heli, FuelFrame& frame) {
    const std::vector<AuxTank>& auxTanks = heli.fuel.auxTanks;
    const double xferStep = XFER_RATE_KGS * frame.deltaTime;

    //A tank that is gone - jettisoned or never fitted - holds no fuel.
    std::vector<bool> present;
    for (std::size_t i = 0; i < auxTanks.size(); ++i) {
        present.push_back(fuelAuxPresent(heli, auxTanks[i]));
        if (!present[i]) frame.auxMass[i] = 0.0;
    }

    for (const bool dependent : {false, true}) {
        for (std::size_t i = 0; i < auxTanks.size(); ++i) {
            const AuxTank& tank = auxTanks[i];
            if ((tank.requiresIdx >= 0) != dependent) continue;
            if (tank.feedsIdx < 0) continue;            //unresolved feedsTank, already logged
            double& src       = frame.auxMass[i];
            double& dst       = frame.fuelMass[tank.feedsIdx];
            const double room = frame.fuelMax[tank.feedsIdx] - dst;
            const bool ready  = tank.requiresIdx < 0 || present[tank.requiresIdx];

            if (present[i] && frame.groupOn[tank.group] && ready && src > 0.0 && room > 0.0) {
                const double flow = std::min({xferStep, src, room});
                src -= flow;
                dst += flow;
                if (flow > 0.0 && !tank.flowVar.empty()) frame.flowing[tank.flowVar] = true;
            }
        }
    }
    return present;
}

}
