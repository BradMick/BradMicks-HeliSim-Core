/* ----------------------------------------------------------------------------
Function: suspensionCarried

Description:
    What the wheels carry to the next machine, or the other Core, that flies the
    aircraft. A held pose does not go: the aircraft at rest is held again on the
    next frame, where it stands.

Parameters:
    None

Returns:
    The variables [Array]
---------------------------------------------------------------------------- */
#include "functions/net/carry.h"

namespace bmkhs {

namespace {

const Carried CARRIED[] = {
    {"bmkhs_wheelCompression", [](Carrier& c, Heli& h) { c.each(h.suspension.wheelCompression); }},
    {"bmkhs_wheelGripBend",    [](Carrier& c, Heli& h) {
        c.open();
        for (std::array<double, 2>& bend : h.suspension.wheelGripBend) {
            c.open();
            c(bend[0]);
            c(bend[1]);
            c.close();
        }
        c.close();
    }},
    {"bmkhs_wheelCastorAngle", [](Carrier& c, Heli& h) { c.each(h.suspension.wheelCastorAngle); }},
    {"bmkhs_suspPlaced",       [](Carrier& c, Heli& h) { c(h.suspension.suspPlaced); }},
    {"bmkhs_suspRestTime",     [](Carrier& c, Heli& h) { c(h.suspension.suspRestTime); }},
    {"bmkhs_suspSleepMass",    [](Carrier& c, Heli& h) { c(h.suspension.suspSleepMass); }},
    {"bmkhs_suspLoadSteady",   [](Carrier& c, Heli& h) { c(h.suspension.suspLoadSteady); }},
    {"bmkhs_suspLoadUntil",    [](Carrier& c, Heli& h) { c(h.suspension.suspLoadUntil); }},
};

}

std::span<const Carried> suspensionCarried() {
    return CARRIED;
}

}
