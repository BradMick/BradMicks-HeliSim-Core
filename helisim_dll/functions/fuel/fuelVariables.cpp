/* ----------------------------------------------------------------------------
Function: fuelVariables

Description:
    Loads the fuel configuration and initialises the fuel and fuel management
    state - tank quantities, capacities, valves and pumps.

    Runs after systemsComponents: a producer that burns fuel is given its tank
    here.

Parameters:
    heli   - The helicopter [Heli]
    config - Its class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/config/config.h"
#include "functions/core/core.h"

#include <algorithm>
#include <cctype>

namespace bmkhs {

namespace {

std::string lower(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

std::string upper(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return text;
}

std::string numbered(const std::string& prefix, int i) {
    return prefix + (i > 9 ? "" : "0") + std::to_string(i);
}

std::vector<std::string> texts(const ConfigArray& array) {
    std::vector<std::string> out;
    for (const ConfigValue& entry : array) {
        const std::string* text = std::get_if<std::string>(&entry.value);
        out.push_back(text ? *text : std::string());
    }
    return out;
}

}

void fuelVariables(Heli& heli, const Config& config) {
    Fuel fuel;
    std::vector<FuelTank> tanks;
    std::vector<std::string> names;
    std::vector<const Config*> declared;

    //Tanks. Each one names its own variables through variableName.
    const int numFuelTanks = static_cast<int>(getNumber(config, "numFuelTanks"));
    for (int i = 1; i <= numFuelTanks; ++i) {
        const Config& t = configPath(configPath(config, "FuelTanks"), numbered("FuelTank", i));
        FuelTank tank;
        tank.variableName = getText(t, "variableName");
        tank.varName      = fuelTankVarName(heli, t, "FuelTank", i, names);
        tank.role         = lower(getText(t, "role"));
        tank.capacity     = getNumber(t, "capacity");
        tank.lowFuelKg    = getNumber(t, "lowFuelKg");
        tank.removable    = getNumber(t, "removable") > 0;
        const std::vector<double> arm = configNumbers(getArray(t, "arm"));
        if (arm.size() == 3) {
            tank.declaredArm = Vec3{arm[0], arm[1], arm[2]};
            tank.arm         = frameDeclaredPosition(heli, tank.declaredArm);
        }
        names.push_back(tank.varName);
        declared.push_back(&t);

        varSeed(heli, tank.varName + "Mass", 0.0);
        varSeed(heli, tank.varName + "Max", tank.capacity);
        varSeed(heli, tank.varName + "Low", tank.lowFuelKg);
        //Fixed tanks are always fitted. A removable one defaults to absent, but the aircraft may have
        //declared it installed before Core was configured.
        const std::string installed = tank.varName + "Installed";
        if (!tank.removable) {
            varSeed(heli, installed, true);
        } else if (!varHas(heli, installed)) {
            varSeed(heli, installed, false);
        }
        //Networked: a dry cell switches itself off for everyone
        if (tank.role == "xfer") varSeed(heli, tank.varName + "XferOn", varTrue(heli, tank.varName + "XferOn"), true);

        const int index = static_cast<int>(tanks.size());
        if (tank.role == "main") fuel.mains.push_back(index);
        if (tank.role == "xfer") fuel.transfers.push_back(index);
        tanks.push_back(std::move(tank));
    }

    //The tank a name means, or -1
    const auto tankIndex = [&names](const std::string& name) {
        const auto found = std::find_if(names.begin(), names.end(), [&name](const std::string& has) { return has == "bmkhs_" + name; });
        return found != names.end() ? static_cast<int>(found - names.begin()) : -1;
    };

    for (const std::string& label : texts(getArray(config, "xferDestinations"))) fuel.xferDestinations.push_back(upper(label));

    //Auxiliary tanks - fuel on a wing station. The arm comes from the station.
    const int numAuxTanks = static_cast<int>(getNumber(config, "numAuxTanks"));
    std::vector<std::string> auxNames;
    for (int i = 1; i <= numAuxTanks; ++i) {
        const Config& t = configPath(configPath(config, "AuxTanks"), numbered("AuxTank", i));
        AuxTank tank;
        tank.varName  = fuelTankVarName(heli, t, "AuxTank", i, auxNames);
        tank.station  = static_cast<int>(getNumber(t, "station"));
        tank.capacity = getNumber(t, "capacity");
        tank.group    = upper(getText(t, "group"));
        auxNames.push_back(tank.varName);

        varSeed(heli, tank.varName + "Mass", 0.0);
        varSeed(heli, tank.varName + "Max", tank.capacity);
        varSeed(heli, tank.varName + "EmptyArmed", false);
        fuel.auxTanks.push_back(std::move(tank));
    }

    //Flow flags. Every path fuel moves along may name a variable that reads true while fuel is moving on it;
    //several paths may share one.
    const auto flowVar = [&fuel](std::string raw) -> std::string {
        if (raw.empty()) return "";
        if (raw.starts_with("bmkhs_")) raw = raw.substr(6);
        const std::string name = "bmkhs_" + raw;
        if (std::find(fuel.flowVars.begin(), fuel.flowVars.end(), name) == fuel.flowVars.end()) fuel.flowVars.push_back(name);
        return name;
    };

    //The aux tanks' named references
    for (int i = 1; i <= numAuxTanks; ++i) {
        const Config& t = configPath(configPath(config, "AuxTanks"), numbered("AuxTank", i));
        AuxTank& tank   = fuel.auxTanks[i - 1];

        const std::string feeds = getText(t, "feedsTank");
        tank.feedsIdx = tankIndex(feeds);
        if (tank.feedsIdx < 0) {
            utilConfigError(heli, "[BMKHS] FUEL CONFIG ERROR: AuxTank" + std::to_string(i) + " feedsTank '" + feeds
                + "' matches no fuel tank variableName. This tank will not transfer.");
        }

        //An empty requires is legitimate - the tank has no prerequisite.
        const std::string needs = getText(t, "requires");
        if (!needs.empty()) {
            const auto found = std::find(auxNames.begin(), auxNames.end(), "bmkhs_" + needs);
            if (found != auxNames.end()) {
                tank.requiresIdx = static_cast<int>(found - auxNames.begin());
            } else {
                utilConfigError(heli, "[BMKHS] FUEL CONFIG ERROR: AuxTank" + std::to_string(i) + " requires '" + needs
                    + "' matches no aux tank variableName. Treating it as having no prerequisite.");
            }
        }
    }

    //A transfer cell's destinations. One that declares none feeds every main.
    for (std::size_t i = 0; i < tanks.size(); ++i) {
        for (const std::unique_ptr<Config>& output : configPath(*declared[i], "Outputs").classes) {
            const std::string name = getText(*output, "tank");
            const int index        = tankIndex(name);
            if (index < 0) {
                utilConfigError(heli, "[BMKHS] FUEL CONFIG ERROR: " + tanks[i].varName + " output '" + output->name + "' names tank '" + name
                    + "', which matches no fuel tank variableName. This output will not transfer.");
            } else {
                tanks[i].outputs.push_back({index, flowVar(getText(*output, "flowingVar"))});
            }
        }
    }
    for (int i = 1; i <= numAuxTanks; ++i) {
        fuel.auxTanks[i - 1].flowVar = flowVar(getText(configPath(configPath(config, "AuxTanks"), numbered("AuxTank", i)), "flowingVar"));
    }
    //The XFER pump's flag per destination, in main order like the labels.
    for (const std::string& name : texts(getArray(config, "xferFlowingVars"))) fuel.xferFlowVars.push_back(flowVar(name));
    for (const std::string& name : fuel.flowVars) varSeed(heli, name, false, true);

    //A tank named by a consumer, as its variable name; "" for "off" or no match.
    const auto tankRef = [&](const std::string& name, const std::string& who) -> std::string {
        //"off" is a deliberate no-fuel source - a selector lever at OFF, say. Not an error.
        if (name.empty() || configSameName(name, "off")) return "";
        const int index = tankIndex(name);
        if (index >= 0) return names[index];
        utilConfigError(heli, "[BMKHS] FUEL CONFIG ERROR: " + who + " names tank '" + name
            + "', which matches no fuel tank variableName. It will have no fuel.");
        return "";
    };

    //Crossfeed positions - the tank each engine draws from in each valve position. The valve starts in the
    //first position declared.
    std::string defaultPos;
    const Config& modes = configPath(config, "CrossfeedModes");
    const std::size_t numModes = std::min(static_cast<std::size_t>(std::max(getNumber(config, "numCrossfeedModes"), 0.0)), modes.classes.size());
    for (std::size_t i = 0; i < numModes; ++i) {
        const Config& mode    = *modes.classes[i];
        const std::string pos = upper(getText(mode, "position"));
        if (defaultPos.empty()) defaultPos = pos;
        std::vector<std::string> sources;
        for (const std::string& name : texts(getArray(mode, "engSources"))) sources.push_back(tankRef(name, "Crossfeed " + pos));
        fuel.crossfeedSources[pos] = std::move(sources);
    }
    varSeed(heli, "bmkhs_crossfeedMode", defaultPos);

    //An engine can name its own fuel selector. Engines without one draw through the crossfeed positions.
    for (const std::unique_ptr<Config>& engine : configPath(config, "Engines").classes) {
        FuelSelector selector;
        selector.control = getText(*engine, "fuelSelector");
        if (!selector.control.empty()) {
            for (const std::string& name : texts(getArray(*engine, "fuelSources"))) selector.sources.push_back(tankRef(name, engine->name + " fuelSources"));
        }
        fuel.engFuelSelectors.push_back(std::move(selector));
    }

    //A producer that burns fuel names its tank.
    for (auto& producer : heli.systems.sysProducers) {
        if (producer.fuelFlow > 0) producer.fuelTank = tankRef(producer.fuelSource, producer.varName);
    }

    //XFER pump selection: "OFF" | "AFT" | "FWD" | "AUTO"
    varSeed(heli, "bmkhs_xferMode", std::string("AUTO"));
    varSeed(heli, "bmkhs_boostOn", false);
    //Aux tanks off - the crew arms them before transfer begins
    varSeed(heli, "bmkhs_lAuxOn", false);
    varSeed(heli, "bmkhs_rAuxOn", false);

    //CHECK sub-mode
    varSeed(heli, "bmkhs_checkMinutes", 15.0);
    varSeed(heli, "bmkhs_checkRunning", false, true);
    varSeed(heli, "bmkhs_checkDone", false, true);
    varSeed(heli, "bmkhs_checkStartTime", 0.0);
    varSeed(heli, "bmkhs_checkStartFuel", 0.0);
    varSeed(heli, "bmkhs_checkActivePlt", false);
    varSeed(heli, "bmkhs_checkActiveCpg", false);
    varSeed(heli, "bmkhs_checkPendingAdvisory", false, true);
    varSeed(heli, "bmkhs_checkStartZulu", std::string());
    varSeed(heli, "bmkhs_checkBurnoutZulu", std::string(), true);
    varSeed(heli, "bmkhs_checkVfrZulu", std::string(), true);
    varSeed(heli, "bmkhs_checkIfrZulu", std::string(), true);
    varSeed(heli, "bmkhs_checkElapsedSec", 0.0);
    varSeed(heli, "bmkhs_checkBurnRate", 0.0, true);

    //Totals the update maintains
    varSeed(heli, "bmkhs_totFuelMass", 0.0);
    varSeed(heli, "bmkhs_maxTotFuelMass", 0.0);

    heli.fuelTanks = std::move(tanks);
    heli.fuel      = std::move(fuel);
}

}
