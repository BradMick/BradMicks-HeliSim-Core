/* ----------------------------------------------------------------------------
Function: frameDeclaredPosition

Description:
    A panel position as a pack declares it, in the model frame Core flies in.

    Arma only: its packs declare panel positions in Object Builder's
    coordinates, and Arma's model frame is offset from those by the model's
    boundingCenter, which the Arma entry gives. No other game has a bounding
    center - a DCS or Unity pack declares its positions from its own model's
    origin, and they are taken as declared.

Parameters:
    heli     - The helicopter [Heli]
    declared - The position as declared, in Core's axes, m [Vec3]

Returns:
    The position in Core's model frame, m [Vec3]
---------------------------------------------------------------------------- */
#include "functions/frame/frame.h"

#include "functions/core/core.h"

namespace bmkhs {

Vec3 frameDeclaredPosition(const Heli& heli, const Vec3& declared) {
    return declared - heli.frame.armaBoundingCenter;
}

}
