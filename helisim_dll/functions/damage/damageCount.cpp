/* ----------------------------------------------------------------------------
Function: damageCount

Description:
    How many members a damage role has on this aircraft - two engines, one
    battery, no pylons. 0 for a role the aircraft did not declare.

Parameters:
    heli - The helicopter [Heli]
    role - Role name, as declared in DamagePoints [String]

Returns:
    Member count [Number]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

namespace bmkhs {

int damageCount(const Heli& heli, const std::string& role) {
    const auto declared = heli.damagePoints.find(role);
    return declared != heli.damagePoints.end() ? static_cast<int>(declared->second.size()) : 0;
}

}
