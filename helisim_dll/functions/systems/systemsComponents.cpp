/* ----------------------------------------------------------------------------
Function: systemsComponents

Description:
    Reads the aircraft's declared components once (components.hpp), publishes
    each from the start, and builds the graph the solve walks.

    The aircraft declares what it has; Core declares nothing. How many members
    a class has is how many hitpoints claim its damage role. Without systems
    Core declares the drivetrain itself: a gearbox to an engine on a
    multi-engine aircraft, and the transmission.

    Runs after controlsVariables: a control's interlocks are in the graph.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

#include <algorithm>

#include "functions/core/core.hpp"
#include "functions/systems/systems.hpp"

namespace bmkhs {

namespace {

std::string textAt(const ConfigArray& array, std::size_t i) {
    const std::string* text = (i < array.size()) ? std::get_if<std::string>(&array[i].value) : nullptr;
    return text ? *text : std::string();
}

double numberAt(const ConfigArray& array, std::size_t i) {
    const double* number = (i < array.size()) ? std::get_if<double>(&array[i].value) : nullptr;
    return number ? *number : 0.0;
}

std::vector<std::string> texts(const ConfigArray& array) {
    std::vector<std::string> out;
    for (std::size_t i = 0; i < array.size(); ++i) out.push_back(textAt(array, i));
    return out;
}

//A component's fields, but for which member it is and what it feeds
void readFields(const Config& c, SystemComponent& component) {
    const double nominal     = getNumber(c, "nominal");
    const double rampSeconds = getNumber(c, "rampSeconds");
    component.damageRole     = getText(c, "damageRole");
    component.gates          = getArray(c, "gate");
    component.drivenBy       = textAt(getArray(c, "drivenBy"), 0);
    component.minDrive       = numberAt(getArray(c, "drivenBy"), 1);
    component.input          = textAt(getArray(c, "input"), 0);
    component.minInput       = numberAt(getArray(c, "input"), 1);
    component.ratio          = isNumber(c, "ratio") ? getNumber(c, "ratio") : 1.0;
    component.requiresVar    = getText(c, "requires");
    component.requiresAbove  = getNumber(c, "requiresAbove");
    component.nominal        = nominal;
    component.rampRate       = (rampSeconds > 0.0) ? nominal / rampSeconds : 0.0;
    component.increment      = getNumber(c, "increment");
    component.networked      = getNumber(c, "networked") > 0.0;
    if (!getText(c, "stateName").empty()) component.stateVar = "bmkhs_" + getText(c, "stateName");
    component.stateAbove     = getNumber(c, "stateAbove");
    component.torqueFrom     = getText(c, "torqueFrom");
    component.tqLimitsFrom   = getText(c, "tqLimitsFrom");
    component.tqLimitsSeFrom = getText(c, "tqLimitsSeFrom");
    if (isArray(c, "breaksOnFailure")) component.breaks = texts(getArray(c, "breaksOnFailure"));
    else if (!getText(c, "breaksOnFailure").empty()) component.breaks = {getText(c, "breaksOnFailure")};
    component.torqueSum      = getNumber(c, "torqueSum") > 0.0;
    component.jitters        = getNumber(c, "jittersTorque") > 0.0;
    component.damages        = texts(getArray(c, "damagesHitpoints"));
    component.fuelSource     = getText(c, "fuelSource");
    component.fuelFlow       = getNumber(c, "fuelFlow") / KG_TO_LBS / 3600.0;

    //One entry for every Outputs class, or the single output field for what feeds only one circuit
    for (const std::unique_ptr<Config>& o : configPath(c, "Outputs").classes) {
        SystemOutput output;
        output.circuit     = getText(*o, "circuit");
        output.ratio       = isNumber(*o, "ratio") ? getNumber(*o, "ratio") : 1.0;
        output.nominal     = getNumber(*o, "nominal");
        output.disengageOn = textAt(getArray(*o, "disengageAbove"), 0);
        output.disengageAt = numberAt(getArray(*o, "disengageAbove"), 1);
        component.outputs.push_back(std::move(output));
    }
    if (component.outputs.empty() && !getText(c, "output").empty()) {
        component.outputs.push_back({.circuit = getText(c, "output"), .ratio = 1.0, .nominal = nominal});
    }
    for (const SystemOutput& output : component.outputs) {
        if (!output.circuit.empty() && std::find(component.feeds.begin(), component.feeds.end(), output.circuit) == component.feeds.end()) {
            component.feeds.push_back(output.circuit);
        }
    }
}

//Every member of a class. A role is counted by the hitpoints that claim it; no role is one member, or
//one to an engine with perEngine. Numbered only where there is more than one: gen1 and gen2, but priHydPsi.
template <typename Component>
void addMembers(const Heli& heli, const Config& c, const Component& component, int engineCount, std::vector<Component>& list) {
    const int count = !component.damageRole.empty() ? damageCount(heli, component.damageRole)
                    : (getNumber(c, "perEngine") > 0.0) ? engineCount : 1;
    for (int i = 0; i < count; ++i) {
        Component member = component;
        member.index     = i;
        member.varName   = "bmkhs_" + getText(c, "variableName") + (count > 1 ? std::to_string(i + 1) : std::string());
        list.push_back(std::move(member));
    }
}

template <typename Component>
void addTorqued(const std::vector<Component>& list, std::vector<SystemTorqued>& torqued) {
    for (const Component& c : list) {
        if (c.tqLimitsFrom.empty() && c.tqLimitsSeFrom.empty()) continue;
        SystemTorqued part;
        part.varName        = c.varName;
        part.damageRole     = c.damageRole;
        part.index          = c.index;
        part.torqueFrom     = c.torqueFrom;
        part.torqueSum      = c.torqueSum;
        part.tqLimitsFrom   = c.tqLimitsFrom;
        part.tqLimitsSeFrom = c.tqLimitsSeFrom;
        part.breaks         = c.breaks;
        part.damages        = c.damages;
        part.jitters        = c.jitters;
        torqued.push_back(std::move(part));
    }
}

void addRef(std::vector<SystemRef>& refs, SystemRef ref) {
    if (std::find(refs.begin(), refs.end(), ref) == refs.end()) refs.push_back(ref);
}

void addReader(Systems& systems, const std::string& circuit, SystemRef ref) {
    if (!circuit.empty()) addRef(systems.sysReaders[circuit], ref);
}

void addWatcher(Systems& systems, const std::string& name, SystemRef ref) {
    if (name.empty()) return;
    for (SystemWatcher& watcher : systems.sysWatchers) {
        if (configSameName(watcher.name, name)) {
            addRef(watcher.refs, ref);
            return;
        }
    }
    systems.sysWatchers.push_back({.name = name, .refs = {ref}});
}

//A gate is a variable or a {circuit, threshold}
void addGates(Systems& systems, const ConfigArray& gates, SystemRef ref) {
    for (const ConfigValue& gate : gates) {
        if (const ConfigArray* circuit = std::get_if<ConfigArray>(&gate.value)) addReader(systems, textAt(*circuit, 0), ref);
        else if (const std::string* name = std::get_if<std::string>(&gate.value)) addWatcher(systems, *name, ref);
    }
}

//What a component reads: its gates, what turns it, what it draws from and the circuits its clutches watch
void addEdges(Systems& systems, const SystemComponent& c, SystemRef ref) {
    addGates(systems, c.gates, ref);
    addReader(systems, c.drivenBy, ref);
    addReader(systems, c.input, ref);
    addWatcher(systems, c.requiresVar, ref);
    for (const SystemOutput& output : c.outputs) addReader(systems, output.disengageOn, ref);
}

}

void systemsComponents(Heli& heli, const Config& config) {
    Systems& systems = heli.systems;
    systems.sysProducers.clear();
    systems.sysConverters.clear();
    systems.sysStorage.clear();
    systems.sysNamed.clear();
    systems.sysConsumers.clear();
    systems.sysTorqued.clear();
    systems.sysCircuits.clear();
    systems.sysFeeds.clear();
    systems.sysProducerFeed.clear();
    systems.sysReaders.clear();
    systems.sysWatchers.clear();

    const int engineCount = damageCount(heli, "engines");

    for (const std::unique_ptr<Config>& c : configPath(config, "Producers").classes) {
        SystemComponent component;
        readFields(*c, component);
        addMembers(heli, *c, component, engineCount, systems.sysProducers);
    }

    for (const std::unique_ptr<Config>& c : configPath(config, "Converters").classes) {
        SystemComponent component;
        readFields(*c, component);
        addMembers(heli, *c, component, engineCount, systems.sysConverters);
    }

    for (const std::unique_ptr<Config>& c : configPath(config, "Storage").classes) {
        SystemStorage store;
        readFields(*c, store);
        store.rechargedBy = textAt(getArray(*c, "rechargedBy"), 0);
        store.minRecharge = numberAt(getArray(*c, "rechargedBy"), 1);
        store.stopBelow   = getNumber(*c, "stopBelow");
        store.startedBy   = getText(*c, "startedBy");
        store.startAbove  = getNumber(*c, "startAbove");
        //Charge is a fraction, so a full-to-empty time converts straight to a rate.
        const double drainSecs    = getNumber(*c, "emerDischarge");
        const double leakSecs     = getNumber(*c, "leakSeconds");
        const double rechargeSecs = getNumber(*c, "startRecharge");
        store.emerRate     = (drainSecs > 0.0) ? 1.0 / drainSecs : 0.0;
        store.leakRate     = (leakSecs > 0.0) ? 1.0 / leakSecs : 0.0;
        store.rechargeRate = 1.0 / ((rechargeSecs > 0.0) ? rechargeSecs : SYS_START_RECHARGE_SEC);
        store.leakStartDmg = getNumber(*c, "leakStartDmg");
        store.drainedBy    = texts(getArray(*c, "drainedBy"));
        addMembers(heli, *c, store, engineCount, systems.sysStorage);
    }
    for (SystemStorage& store : systems.sysStorage) {
        store.chargeVar  = store.varName + "Charge";
        store.startOkVar = store.varName + "StartOk";
    }

    //Everything declared is published from the start. systemsVariables' own seeds stand. Without systems nothing is
    //ever solved, so the seed is final and reads as running; with them it starts cold and dark.
    const bool noSystems = !heli.useSystems;
    const auto seed = [&](const std::string& name, const VarValue& value, bool networked) {
        if (name == "bmkhs_") return;
        const bool supplied = configSameName(name, "bmkhs_fltCtrlsSupplied") || configSameName(name, "bmkhs_tailRtrSupplied")
                           || configSameName(name, "bmkhs_tailRtrDriven");
        if (supplied ? systems.suppliedSeeded : varHas(heli, name)) return;
        varSeed(heli, name, value, networked);
    };

    for (const std::vector<SystemComponent>* list : {&systems.sysProducers, &systems.sysConverters}) {
        for (const SystemComponent& c : *list) {
            seed(c.varName, noSystems ? c.nominal : 0.0, c.networked);
            if (!c.stateVar.empty()) seed(c.stateVar, noSystems, true);
        }
    }
    //A store holds its charge either way - that is state, not supply.
    for (const SystemStorage& store : systems.sysStorage) {
        seed(store.chargeVar, 1.0, false);
        const double value = store.nominal * varNumber(heli, store.chargeVar, 1.0);
        seed(store.varName, value, store.networked);
        if (!store.stateVar.empty()) seed(store.stateVar, value >= store.stateAbove, true);
    }

    //Circuits that publish their own state
    for (const std::unique_ptr<Config>& c : configPath(config, "Circuits").classes) {
        SystemNamed named;
        named.varName  = "bmkhs_" + getText(*c, "variableName");
        named.circuit  = getText(*c, "circuit");
        named.minValue = getNumber(*c, "minValue");
        seed(named.varName, noSystems, getNumber(*c, "networked") > 0.0);
        systems.sysNamed.push_back(std::move(named));
    }

    //Consumers - suppliedBy is an OR, or an AND with needsAll.
    for (const std::unique_ptr<Config>& c : configPath(config, "Consumers").classes) {
        SystemConsumer consumer;
        consumer.varName  = "bmkhs_" + getText(*c, "variableName");
        consumer.needsAll = getNumber(*c, "needsAll") > 0.0;
        for (const ConfigValue& entry : getArray(*c, "suppliedBy")) {
            const ConfigArray* supply = std::get_if<ConfigArray>(&entry.value);
            if (supply) consumer.circuits.push_back({textAt(*supply, 0), numberAt(*supply, 1)});
        }
        seed(consumer.varName, noSystems, getNumber(*c, "networked") > 0.0);
        systems.sysConsumers.push_back(std::move(consumer));
    }
    systems.suppliedSeeded = true;

    //Every circuit there is, from the start: a pack may ask for one nothing feeds yet, and a packet's list is the same on
    //every machine. The rotor's own is fed by the flight model, not declared.
    const auto circuit = [&systems](const std::string& name) { if (!name.empty()) systems.sysCircuits.try_emplace(name, 0.0); };
    if (heli.useSystems) circuit("Nr");
    for (const std::vector<SystemComponent>* list : {&systems.sysProducers, &systems.sysConverters}) {
        for (const SystemComponent& c : *list) for (const std::string& fed : c.feeds) circuit(fed);
    }
    for (const SystemStorage& store : systems.sysStorage) for (const std::string& fed : store.feeds) circuit(fed);
    for (const SystemNamed& named : systems.sysNamed) circuit(named.circuit);
    for (const SystemConsumer& consumer : systems.sysConsumers) for (const SystemConsumer::Supply& supply : consumer.circuits) circuit(supply.circuit);

    //Anything rated for a torque - the limits are the engines', looked up when used
    if (heli.useSystems) {
        addTorqued(systems.sysProducers, systems.sysTorqued);
        addTorqued(systems.sysConverters, systems.sysTorqued);
        addTorqued(systems.sysStorage, systems.sysTorqued);
    } else {
        //A gearbox carries its own engine, and only enough to hurt it when that engine is doing the work of two.
        //Come apart, it unloads and overspeeds that engine.
        if (engineCount > 1) {
            for (int i = 0; i < engineCount; ++i) {
                SystemTorqued gearbox;
                gearbox.varName        = "bmkhs_noseGearbox" + std::to_string(i + 1);
                gearbox.index          = i;
                gearbox.torqueFrom     = "bmkhs_engPctTq";
                gearbox.tqLimitsSeFrom = "tqLimitsSe";
                gearbox.breaks         = {"bmkhs_engineOverspeed"};
                gearbox.jitters        = true;
                systems.sysTorqued.push_back(std::move(gearbox));
            }
        }
        //The transmission carries every engine summed, rated to their twin limits. It holds the rotors up, so it takes
        //them with it, and unloaded every engine overspeeds.
        SystemTorqued transmission;
        transmission.varName      = "bmkhs_transmission";
        transmission.torqueFrom   = "bmkhs_engPctTq";
        transmission.torqueSum    = true;
        transmission.tqLimitsFrom = "tqLimits";
        transmission.breaks       = {"mainRotor", "tailRotor", "bmkhs_engineOverspeed"};
        transmission.jitters      = true;
        systems.sysTorqued.push_back(std::move(transmission));
    }
    //A torque-rated part with no damage role has no hitpoint to hold its damage, so Core keeps it.
    for (SystemTorqued& part : systems.sysTorqued) {
        if (part.damageRole.empty() && part.damages.empty()) {
            part.damageVar = part.varName + "Dmg";
            varSeed(heli, part.damageVar, 0.0);
        }
    }

    //The graph, from the fields each component already declares
    for (std::size_t i = 0; i < systems.sysProducers.size(); ++i) {
        addEdges(systems, systems.sysProducers[i], {SystemKind::producer, static_cast<int>(i)});
    }
    for (std::size_t i = 0; i < systems.sysConverters.size(); ++i) {
        addEdges(systems, systems.sysConverters[i], {SystemKind::converter, static_cast<int>(i)});
    }
    for (std::size_t i = 0; i < systems.sysStorage.size(); ++i) {
        const SystemRef ref{SystemKind::storage, static_cast<int>(i)};
        addEdges(systems, systems.sysStorage[i], ref);
        addReader(systems, systems.sysStorage[i].rechargedBy, ref);
        addWatcher(systems, systems.sysStorage[i].startedBy, ref);
    }
    //A control is no component and feeds no circuit, but its interlocks are read like a gate and wake it the same way
    for (std::size_t i = 0; i < heli.controls.ctrlList.size(); ++i) {
        const Control& ctl = heli.controls.ctrlList[i];
        const SystemRef ref{SystemKind::control, static_cast<int>(i)};
        addGates(systems, ctl.enabledBy, ref);
        addGates(systems, ctl.inhibitedBy, ref);
    }
}

}
