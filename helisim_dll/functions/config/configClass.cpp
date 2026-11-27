/* ----------------------------------------------------------------------------
Function: configClass

Description:
    Finds a class inside a class - its own, or the nearest it inherits. What
    config >> "name" is in SQF.

Parameters:
    config - The class to look in [Config]
    name   - The name of the class wanted [String]

Returns:
    The class, or nothing where it is not declared
---------------------------------------------------------------------------- */
#include "functions/config/config.h"

namespace bmkhs {

const Config* configClass(const Config& config, std::string_view name) {
    for (const Config* from = &config; from; from = from->parent) {
        for (const std::unique_ptr<Config>& child : from->classes) {
            if (configSameName(child->name, name)) return child.get();
        }
    }
    return nullptr;
}

}
