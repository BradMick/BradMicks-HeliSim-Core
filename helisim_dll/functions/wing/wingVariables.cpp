/* ----------------------------------------------------------------------------
Function: wingVariables

Description:
    Loads the per-wing configuration: every class in Wings, so an aircraft
    declares as many lifting surfaces as it has - wings, fins, stabilators - or
    none at all.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void wingVariables(Heli& heli, const Config& config) {
    std::vector<Wing> wings;

    for (const std::unique_ptr<Config>& w : configPath(config, "Wings").classes) {
        Wing wing;
        wing.numElements  = getNumber(*w, "numElements");
        wing.chordLinePos = getNumber(*w, "chordLinePos");
        wing.name         = getText(*w, "name");
        wing.facing       = getText(*w, "facing");
        wing.airfoil      = getText(*w, "airfoil");
        std::transform(wing.facing.begin(), wing.facing.end(), wing.facing.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        //What of the main rotor's induced flow reaches it, by the wake's skew and the disc's tilt aft, deg - optional
        //One table: its header the tilts, each row the skew, the share down at each tilt, then the share aft
        const ConfigArray wakeTable = getArray(*w, "rotorWake");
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
        wing.rotorWakeDown = wake(false);
        wing.rotorWakeAft  = wake(true);
        //Dynamic pressure ratio - optional, 1.0 when not declared
        wing.dynPressureRatio = isNumber(*w, "dynPressureRatio") ? getNumber(*w, "dynPressureRatio") : 1.0;
        for (const ConfigValue& panel : getArray(*w, "panels")) {
            const ConfigArray* corners = std::get_if<ConfigArray>(&panel.value);
            std::array<Vec3, 4> quad{};
            for (std::size_t k = 0; corners && k < 4 && k < corners->size(); ++k) {
                const ConfigArray* corner = std::get_if<ConfigArray>(&(*corners)[k].value);
                const std::vector<double> xyz = corner ? configNumbers(*corner) : std::vector<double>{};
                const Vec3 position{xyz.size() > 0 ? xyz[0] : 0.0, xyz.size() > 1 ? xyz[1] : 0.0, xyz.size() > 2 ? xyz[2] : 0.0};
                //As declared, in the frame Core flies in - Arma's are offset by its boundingCenter
                quad[k] = frameDeclaredPosition(heli, position);
            }
            wing.panels.push_back(quad);
        }
        //The surface acts as one: its summed area at its area-weighted center
        wing.elements = aeroSurface(wing.panels, wing.facing, wing.numElements, wing.chordLinePos);
        if (!wing.elements.empty()) wing.elements = {aeroSurfaceGroup(wing.elements)};

        //The surface NAMES itself, so a table or a readout says "vertical fin" rather than wing 3.
        if (wing.name.empty()) wing.name = "wing " + std::to_string(wings.size() + 1);

        //Section resolved once at init, not per element per frame.
        wing.airfoilTable = airfoilGet(heli, wing.airfoil, wing.name).table;

        //The stabilator's incidence by collective and airspeed, header row in kt - held in m/s
        if (configSameName(wing.name, "stabilator")) {
            ConfigArray grid    = getArray(*w, "heliSimStabTable");
            ConfigArray* header = grid.empty() ? nullptr : std::get_if<ConfigArray>(&grid[0].value);
            for (std::size_t cell = 0; header && cell < header->size(); ++cell) {
                if (double* value = std::get_if<double>(&(*header)[cell].value)) *value = *value * KNOTS_TO_MPS;
            }
            wing.heliSimStabTable = mathBuildInterpGrid(heli, grid, "heliSimStabTable");
        }

        wings.push_back(std::move(wing));
    }

    heli.wings = std::move(wings);
    heli.stabilatorPosition = 0.0;
}

}
