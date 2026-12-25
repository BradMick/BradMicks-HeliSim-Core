/* ----------------------------------------------------------------------------
Function: suspensionCastor

Description:
    A castoring wheel's swivel. Pinned, it sits along the aircraft's long axis.
    Free, it trails its swivel axis and follows the direction it is moving. The
    pin only drops in once the wheel swings back near centre - suspensionUpdate
    works that out ahead of its exits.

Parameters:
    heli      - The helicopter [Heli]
    index     - Wheel index [Number]
    onGround  - The wheel is on the ground [Bool]
    velX      - Contact point velocity across the aircraft, model frame, m/s [Number]
    velY      - Contact point velocity along the aircraft, model frame, m/s [Number]
    yawRate   - Aircraft yaw rate, rad/s, positive clockwise from above [Number]
    deltaTime - Frame time, s [Number]

Returns:
    Swivel angle, deg clockwise from above [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <cmath>

#include "functions/suspension/suspension.hpp"

namespace bmkhs {

double suspensionCastor(Heli& heli, std::size_t index, bool onGround, double velX, double velY, double yawRate, double deltaTime) {
    Suspension& suspension = heli.suspension;
    Wheel& wheel           = suspension.wheels[index];
    double angle           = suspension.wheelCastorAngle[index];

    if (suspension.wheelCastorPinned[index]) {
        angle = 0.0;
    } else if (onGround) {
        const double speed = std::hypot(velX, velY);

        //Closes on its direction of travel over one trail length rolled
        if (speed > 0.01) {
            const double error = std::fmod(atan2Deg(velX, velY) - angle + 540.0, 360.0) - 180.0;
            angle += error * (1.0 - std::exp(-speed * deltaTime / suspension.castorTrail));
        }

        //A wheel standing still stays put while the aircraft turns over it
        angle -= deg(yawRate * deltaTime);
        angle = std::fmod(angle + 540.0, 360.0) - 180.0;
    }
    suspension.wheelCastorAngle[index] = angle;

    //Only when it has visibly moved: the animation goes to every machine
    if (!wheel.animationSource.empty() && std::abs(angle - wheel.castorAnimated) > SUSP_CASTOR_ANIM_STEP) wheel.castorAnimated = angle;

    return angle;
}

}
