/* ----------------------------------------------------------------------------
Function: varSeed, varSet

Description:
    Writes one of the aircraft's variables, by name - setVariable. varSeed
    declares it at init and says whether every machine is told of it.

Parameters:
    heli      - The helicopter [Heli]
    name      - The variable [String]
    value     - Its value
    networked - Every machine in a multiplayer game is told [Boolean]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void varSeed(Heli& heli, std::string_view name, const VarValue& value, bool networked) {
    if (const BoundVar* bound = varBound(name)) {
        bound->set(heli, value);
        return;
    }
    heli.vars.insert_or_assign(std::string(name), Var{value, networked});
}

void varSet(Heli& heli, std::string_view name, const VarValue& value) {
    if (const BoundVar* bound = varBound(name)) {
        bound->set(heli, value);
        return;
    }
    const auto found = heli.vars.find(name);
    if (found != heli.vars.end()) {
        found->second.value = value;
    } else {
        heli.vars.emplace(std::string(name), Var{value, false});
    }
}

}