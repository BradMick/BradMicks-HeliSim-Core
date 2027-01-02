/* ----------------------------------------------------------------------------
Function: fuselageVariables

Description:
    Loads the fuselage panel configuration: the top, side and front sets.

    Each set is found by its name rather than by position, and acts as one
    element: its summed area at its area-weighted center.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

const FuselagePanelSet* fuselagePanelSet(const Heli& heli, const std::string& name) {
    for (const FuselagePanelSet& set : heli.fuselagePanels) {
        if (set.name == name) return &set;
    }
    return nullptr;
}

void fuselageVariables(Heli& heli, const Config& config) {
    std::vector<FuselagePanelSet> panelSets;

    //One entry for every set
    const double numElements  = getNumber(config, "numElements");
    const double chordLinePos = getNumber(config, "chordLinePos");

    for (const std::unique_ptr<Config>& p : configPath(config, "FuselagePanels").classes) {
        FuselagePanelSet set;
        set.name   = getText(*p, "name");
        set.facing = getText(*p, "facing");
        std::transform(set.facing.begin(), set.facing.end(), set.facing.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        set.coefTable     = configRows<4>(getArray(*p, "coefTable"));
        set.dragCoefTable = configRows<2>(getArray(*p, "dragCoefTable"));
        const auto [down, aft] = rotorWakeTables(heli, *p);
        set.rotorWakeDown = down;
        set.rotorWakeAft  = aft;
        set.numElements   = numElements;
        set.chordLinePos  = chordLinePos;
        for (const ConfigValue& panel : getArray(*p, "panels")) {
            const ConfigArray* corners = std::get_if<ConfigArray>(&panel.value);
            std::array<Vec3, 4> quad{};
            for (std::size_t k = 0; corners && k < 4 && k < corners->size(); ++k) {
                const ConfigArray* corner = std::get_if<ConfigArray>(&(*corners)[k].value);
                const std::vector<double> xyz = corner ? configNumbers(*corner) : std::vector<double>{};
                const Vec3 position{xyz.size() > 0 ? xyz[0] : 0.0, xyz.size() > 1 ? xyz[1] : 0.0, xyz.size() > 2 ? xyz[2] : 0.0};
                //As declared, in the frame Core flies in - Arma's are offset by its boundingCenter
                quad[k] = frameDeclaredPosition(heli, position);
            }
            set.panels.push_back(quad);
        }

        //The set acts as one: its summed area at its area-weighted center
        const std::vector<AeroElement> elements = aeroSurface(set.panels, set.facing, set.numElements, set.chordLinePos);
        if (!elements.empty()) set.elements.push_back(aeroSurfaceGroup(elements));

        //Keyed by what the set IS, so nothing downstream assumes set 0 is the top. A name declared again takes its place.
        const auto declared = std::find_if(panelSets.begin(), panelSets.end(),
            [&set](const FuselagePanelSet& other) { return other.name == set.name; });
        if (declared != panelSets.end()) *declared = std::move(set);
        else panelSets.push_back(std::move(set));
    }

    heli.fuselagePanels = std::move(panelSets);
}

}
