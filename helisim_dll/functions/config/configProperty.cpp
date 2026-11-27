/* ----------------------------------------------------------------------------
Function: configProperty

Description:
    Finds a property of a class - its own, or the nearest it inherits.

Parameters:
    config - The class [Config]
    name   - The property's name [String]

Returns:
    The property's value, or nothing where it is not declared
---------------------------------------------------------------------------- */
#include "functions/config/config.h"

namespace bmkhs {

const ConfigValue* configProperty(const Config& config, std::string_view name) {
    for (const Config* from = &config; from; from = from->parent) {
        for (const ConfigProperty& property : from->properties) {
            if (configSameName(property.name, name)) return &property.value;
        }
    }
    return nullptr;
}

}
