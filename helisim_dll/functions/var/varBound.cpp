/* ----------------------------------------------------------------------------
Function: varBound, varBoundAll

Description:
    The names that are Core's own fields, every group's list as one.

Parameters:
    name - The variable [String]

Returns:
    The field, or null where the name is none of them
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

namespace {

struct Bound {
    std::vector<const BoundVar*> all;
    std::unordered_map<std::string_view, const BoundVar*, VarHash, VarSame> byName;

    Bound() {
        for (const std::span<const BoundVar> group : {systemsBound(), fmcBound(), engineBound()}) {
            for (const BoundVar& bound : group) {
                all.push_back(&bound);
                byName.emplace(bound.name, &bound);
            }
        }
    }
};

const Bound& bound() {
    static const Bound list;
    return list;
}

}

const BoundVar* varBound(std::string_view name) {
    const auto found = bound().byName.find(name);
    return found != bound().byName.end() ? found->second : nullptr;
}

std::span<const BoundVar* const> varBoundAll() {
    return bound().all;
}

}