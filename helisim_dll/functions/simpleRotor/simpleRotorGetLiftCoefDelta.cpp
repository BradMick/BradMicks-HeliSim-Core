/* ----------------------------------------------------------------------------
Function: simpleRotorGetLiftCoefDelta

Description:
    One blade's lift coefficient change from the controls, mixed for the
    control scheme into a roll and a pitch part. simpleRotor adds the two.

Parameters:
    heli      - The helicopter [Heli]
    rotor     - That rotor's config [SimpleRotor]
    psi       - Where the blade is round the disc, deg [Number]
    controls  - What the controls ask of the rotor [SimpleRotorControls]
    rollLift  - The cyclic's roll lift coefficient change, from its table [Number]
    pitchLift - The cyclic's pitch lift coefficient change, from its table [Number]

Returns:
    The roll part and the pitch part [LiftCoefDelta]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include "functions/rotor/rotor.hpp"

namespace bmkhs {

LiftCoefDelta simpleRotorGetLiftCoefDelta(const Heli& heli, const SimpleRotor& rotor, double psi,
    const SimpleRotorControls& controls, double rollLift, double pitchLift) {
    LiftCoefDelta delta;

    switch (heli.controlScheme) {
        case CONVENTIONAL: {
            delta.rollLiftCoef  = rollLift  * cosDeg(psi);
            delta.pitchLiftCoef = pitchLift * sinDeg(psi);
            break;
        }
        case TANDEM: {
            //Pedal is lateral cyclic on each rotor, opposite ways; fore/aft stick is lift moved from
            //one rotor to the other, the same on every blade.
            const double roll  = rollLift * cosDeg(psi);
            const double pitch = (pitchLift * sinDeg(psi))
                               + (controls.tandemPitchOutput * rotor.tandemPitchLiftCoef);
            const double yaw   = controls.tandemYawOutput * cosDeg(psi) * rotor.tandemYawLiftCoef;
            delta.rollLiftCoef  = roll + yaw;
            delta.pitchLiftCoef = pitch;
            break;
        }
        default: break;
    }

    return delta;
}

}
