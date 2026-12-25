/* ----------------------------------------------------------------------------
Function: dcsFuelPlace

Description:
    Puts DCS's two loads of fuel at the pack's tanks: the internal fuel at its
    main tank, a fitted external tank's at its transfer tank. With no transfer
    tank declared, the external fuel stays where DCS says its station is.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/dcs/dcs.h"

namespace bmkhs {

void dcsFuelPlace(Heli& heli) {
    Dcs& dcs = dcsEntry();
    bool mainPlaced = false;
    for (const FuelTank& tank : heli.fuelTanks) {
        const Vec3 position = frameFromCore(Game::dcs, Axes::model, Quantity::vector, tank.arm);
        if (tank.role == "main" && !mainPlaced) {
            dcs.internalFuel.position = position;
            mainPlaced = true;
        } else if (tank.role == "xfer") {
            dcs.externalFuel.position = position;
            dcs.externalPlaced = true;
        }
    }
}

}
