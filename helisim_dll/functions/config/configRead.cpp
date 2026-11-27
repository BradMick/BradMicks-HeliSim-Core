/* ----------------------------------------------------------------------------
Function: configRead

Description:
    Reads a pack's declarations from its .hpp files, as written for Arma.

Parameters:
    path   - The file to read; the files it includes are read with it [String]
    config - Receives what the file declares [Config]
    error  - Receives the file, line and reason where it cannot be read [String]

Returns:
    True when the file was read
---------------------------------------------------------------------------- */
#include "functions/config/config.h"

namespace bmkhs {

bool configRead(const std::string& path, Config& config, std::string& error) {
    std::string text;
    std::vector<ConfigOrigin> origins;
    return configPreprocess(path, text, origins, error) && configParse(text, origins, config, error);
}

}
