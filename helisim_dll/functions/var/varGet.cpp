/* ----------------------------------------------------------------------------
Function: varHas, varGet, varTrue, varNumber, varText

Description:
    One of the aircraft's variables, by name - getVariable.

Parameters:
    heli - The helicopter [Heli]
    name - The variable [String]
    none - What a name nobody has written reads as

Returns:
    Its value. varGet gives false for a name nobody has written
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

bool varHas(const Heli& heli, std::string_view name) {
    return varBound(name) || heli.vars.find(name) != heli.vars.end();
}

VarValue varGet(const Heli& heli, std::string_view name) {
    if (const BoundVar* bound = varBound(name)) return bound->get(heli);
    const auto found = heli.vars.find(name);
    return found != heli.vars.end() ? found->second.value : VarValue(false);
}

bool varTrue(const Heli& heli, std::string_view name, bool none) {
    return varHas(heli, name) ? varAsTrue(varGet(heli, name)) : none;
}

double varNumber(const Heli& heli, std::string_view name, double none) {
    return varHas(heli, name) ? varAsNumber(varGet(heli, name)) : none;
}

std::string varText(const Heli& heli, std::string_view name) {
    const VarValue value    = varGet(heli, name);
    const std::string* text = std::get_if<std::string>(&value);
    return text ? *text : std::string();
}

}