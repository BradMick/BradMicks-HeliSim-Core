/* ----------------------------------------------------------------------------
Function: airfoilGet

Description:
    Returns the lift/drag table for a named airfoil section.

    A name that matches nothing is a config error, not a silent zero: an empty
    table interpolates to no lift at all, which reads as a broken airframe
    rather than a broken config. The error is said once and an empty table
    returned, so the aircraft still runs.

Parameters:
    heli     - The helicopter [Heli]
    name     - The airfoil name, as declared in the Airfoils config [String]
    askedFor - What is asking, for the error text, e.g. "rotor 1" [String]

Returns:
    The {AoA, CL, CD} table, or an empty one if the name is unknown [AirfoilTable]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

namespace bmkhs {

const AirfoilTable& airfoilGet(Heli& heli, const std::string& name, const std::string& askedFor) {
    static const AirfoilTable none;

    for (const Airfoil& airfoil : heli.airfoils) {
        if (airfoil.name == name) return airfoil.table;
    }

    std::string known = "[";
    for (const Airfoil& airfoil : heli.airfoils) {
        if (known.size() > 1) known += ",";
        known += "\"" + airfoil.name + "\"";
    }
    known += "]";
    utilConfigError(heli, "[BMKHS] AIRFOIL CONFIG ERROR: " + askedFor + " asks for airfoil '" + name
        + "', which is not declared. Known: " + known + ".");
    return none;
}

}
