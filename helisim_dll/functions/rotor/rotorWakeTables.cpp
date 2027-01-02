/* ----------------------------------------------------------------------------
Function: rotorWakeTables

Description:
    A surface's rotorWake[], what of the main rotor's induced flow reaches it by
    the wake's skew and the disc's tilt aft, deg, cut in two for
    rotorWakeSolver. One table: its header the tilts, each row the skew, the
    share down at each tilt, then the share aft. Optional.

Parameters:
    heli    - The helicopter [Heli]
    surface - The surface's class [Config]

Returns:
    The shares down and the shares aft, empty where it declares none [InterpGrid, InterpGrid]
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

std::array<InterpGrid, 2> rotorWakeTables(Heli& heli, const Config& surface) {
    const ConfigArray wakeTable = getArray(surface, "rotorWake");
    const auto wake = [&](bool aft) {
        if (wakeTable.empty()) return InterpGrid{};
        const ConfigArray* header = std::get_if<ConfigArray>(&wakeTable[0].value);
        const std::size_t tilts   = (header && !header->empty()) ? header->size() - 1 : 0;
        ConfigArray grid;
        for (std::size_t r = 0; r < wakeTable.size(); ++r) {
            const ConfigArray* cells = std::get_if<ConfigArray>(&wakeTable[r].value);
            const std::size_t from   = (aft && r > 0) ? 1 + tilts : 1;
            ConfigArray row;
            if (cells && !cells->empty()) row.push_back((*cells)[0]);
            for (std::size_t k = from; cells && k < from + tilts && k < cells->size(); ++k) row.push_back((*cells)[k]);
            grid.push_back({row});
        }
        return mathBuildInterpGrid(heli, grid, "rotorWake");
    };
    return {wake(false), wake(true)};
}

}
