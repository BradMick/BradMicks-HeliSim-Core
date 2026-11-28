/* ----------------------------------------------------------------------------
Function: damageGet

Description:
    Returns the damage on a system Core models, 0 to 1.

    A role the aircraft did not declare returns 0 - undamaged - because no
    hitpoint means nothing can break it. An aircraft with no pylons is not an
    aircraft with broken pylons.

    A hitpoint the sim does not name reads -1, which sums and comparisons
    downstream would treat as a real value. That is clamped here so no caller
    has to know about it.

    With several members - engines, generators, pylons - the WORST is returned
    by default, since that is what "is this system damaged" nearly always
    means. Pass an index for one specific member.

Parameters:
    heli  - The helicopter [Heli]
    role  - Role name, as declared in DamagePoints [String]
    index - Which member, or -1 for the worst of them [Number, optional]

Returns:
    Damage 0..1 [Number]
---------------------------------------------------------------------------- */
#include "functions/damage/damage.h"

#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

double damageGet(const Heli& heli, const std::string& role, int index) {
    const auto declared = heli.damagePoints.find(role);
    if (declared == heli.damagePoints.end() || declared->second.empty()) return 0.0;
    const std::vector<std::string>& points = declared->second;

    const auto hitPointDamage = [&heli](const std::string& hitPoint) {
        const auto hit = heli.sim.hitPointDamage.find(hitPoint);
        return std::max((hit != heli.sim.hitPointDamage.end()) ? hit->second : -1.0, 0.0);
    };

    if (index >= 0) {
        if (static_cast<std::size_t>(index) >= points.size() || points[index].empty()) return 0.0;
        return hitPointDamage(points[index]);
    }

    double worst = 0.0;
    for (const std::string& hitPoint : points) worst = std::max(worst, hitPointDamage(hitPoint));
    return worst;
}

}
