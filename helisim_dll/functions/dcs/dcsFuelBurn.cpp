/* ----------------------------------------------------------------------------
Function: dcsFuelBurn

Description:
    Takes the frame's fuel from the tanks: the external tank's first, then the
    internal. An engine with none left has no fuel at its pump. Where DCS gives
    no fuel, or gives it without limit, none is taken.

Parameters:
    heli - The helicopter [Heli]
    dt   - The frame time, s [Number]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/dcs/dcs.h"

#include <algorithm>

namespace bmkhs {

void dcsFuelBurn(Heli& heli, double dt) {
    Dcs& dcs = dcsEntry();
    if (!dcs.fuelGiven) return;

    if (!dcs.fuelUnlimited) {
        double burned = 0.0;
        for (const EngineRuntime& runtime : heli.engineRuntime) burned += std::max(0.0, runtime.engFuelFlow) * dt;
        const double external = std::min(burned, dcs.externalFuel.mass);
        dcs.externalFuel.mass -= external;
        dcs.internalFuel.mass -= std::min(burned - external, dcs.internalFuel.mass);
    }

    const bool fuelAvail = dcs.fuelUnlimited || dcs.internalFuel.mass + dcs.externalFuel.mass > 0.0;
    for (EngineRuntime& runtime : heli.engineRuntime) runtime.engFuelAvail = fuelAvail;
}

}
