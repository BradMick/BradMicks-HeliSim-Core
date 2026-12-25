/* ----------------------------------------------------------------------------
Function: dcsAmmoUpdate

Description:
    What DCS leaves out of the guns' rounds, at the pack's own place for them:
    the rounds left times what a linked round weighs over what DCS weighs it as.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/frame/frame.h"

namespace bmkhs {

void dcsAmmoUpdate(Heli& heli) {
    Dcs& dcs = dcsEntry();
    for (const DcsGun& gun : heli.dcsPack.guns) {
        DcsLoad& load = dcs.ammo[gun.station];
        load.mass     = dcs.rounds[gun.station] * (gun.roundMass - gun.roundMassDcs);
        load.position = frameFromCore(Game::dcs, Axes::model, Quantity::vector, gun.arm);
    }
}

}