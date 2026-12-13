/* ----------------------------------------------------------------------------
Function: coreRotorRpm

Description:
    A rotor's speed this frame, as the simple rotor flew it - for the sim's
    rotor, its animation and sound.

Parameters:
    heli  - The caller's number for the aircraft [Number]
    rotor - The rotor, in the order the pack declares them [Number]

Returns:
    rpm; 0 for a rotor not declared [Number]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"

double coreRotorRpm(int heli, int rotor) {
    const bmkhs::Heli& helicopter = bmkhs::coreHeli(heli);
    if (rotor < 0 || rotor >= static_cast<int>(helicopter.simpleRotorRuntime.size())) return 0.0;

    return helicopter.simpleRotorRuntime[rotor].rpm;
}
