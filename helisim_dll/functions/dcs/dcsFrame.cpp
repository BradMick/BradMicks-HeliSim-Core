/* ----------------------------------------------------------------------------
Function: dcsVectorToCore, dcsVectorFromCore, dcsPositionToCore, dcsPositionFromCore

Description:
    Between DCS's model and the model the pack was fitted on. The axes are
    frameToCore's. A DCS model drawn at another pitch, or about another origin,
    than the pack's is turned and moved here, by what the pack declares
    (DcsPack): dcsPitch and dcsOrigin. With neither declared nothing moves.

Parameters:
    heli     - The helicopter [Heli]
    quantity - A vector, or a rotation [Quantity]
    value    - The value: DCS's body axes, or Core's model frame [Vec3]

Returns:
    The value in the other [Vec3]
---------------------------------------------------------------------------- */
#include "functions/dcs/dcs.h"

#include "functions/core/core.h"

namespace bmkhs {

Vec3 dcsVectorToCore(const Heli& heli, Quantity quantity, const Vec3& value) {
    const Vec3 v   = frameToCore(Game::dcs, Axes::model, quantity, value);
    const double c = cosDeg(heli.dcsPack.pitch);
    const double s = sinDeg(heli.dcsPack.pitch);
    return {v.x, (v.y * c) - (v.z * s), (v.z * c) + (v.y * s)};
}

Vec3 dcsVectorFromCore(const Heli& heli, Quantity quantity, const Vec3& value) {
    const double c = cosDeg(heli.dcsPack.pitch);
    const double s = sinDeg(heli.dcsPack.pitch);
    return frameFromCore(Game::dcs, Axes::model, quantity, {value.x, (value.y * c) + (value.z * s), (value.z * c) - (value.y * s)});
}

Vec3 dcsPositionToCore(const Heli& heli, const Vec3& value) {
    return heli.dcsPack.origin + dcsVectorToCore(heli, Quantity::vector, value);
}

Vec3 dcsPositionFromCore(const Heli& heli, const Vec3& value) {
    return dcsVectorFromCore(heli, Quantity::vector, value - heli.dcsPack.origin);
}

}
