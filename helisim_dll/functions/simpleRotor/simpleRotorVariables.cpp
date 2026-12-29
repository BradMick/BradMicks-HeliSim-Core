/* ----------------------------------------------------------------------------
Function: simpleRotorVariables

Description:
    Loads the simple rotor configuration and initialises rotor state.

    Each rotor becomes one SimpleRotor, its fields named for the config's own
    properties, so a knob is found the same way in a pack, here and wherever
    it is used. What it carries frame to frame is its SimpleRotorRuntime.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>
#include <cstdio>
#include <initializer_list>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

//The first rotor of a kind's field; 0 where there is none
static double rateOf(const std::vector<SimpleRotor>& rotors, int kind, double SimpleRotor::*field) {
    for (const SimpleRotor& rotor : rotors) if (rotor.type == kind) return rotor.*field;
    return 0.0;
}

//The turn rates against what is typical of the aircraft's rateClass - to the log. An open range has no top.
static void reportRates(Heli& heli, const std::vector<SimpleRotor>& rotors, const std::string& rateClass) {
    struct Range { double low; double high; };
    struct Typical { const char* name; Range pitch; Range roll; Range yaw; bool open; };
    static const Typical classes[] = {
        {"cargo",   {10, 20}, {20,  40}, {20, 40}, false},
        {"utility", {20, 35}, {40,  65}, {40, 60}, false},
        {"light",   {30, 45}, {50,  80}, {50, 80}, false},
        {"attack",  {35, 55}, {70, 110}, {60, 95}, true},
    };
    const Typical* typical = nullptr;
    for (const Typical& each : classes) if (configSameName(each.name, rateClass)) typical = &each;
    const auto line = [&](const char* axis, int kind, double SimpleRotor::*field, Range Typical::*range) {
        const double rate = rateOf(rotors, kind, field);
        char text[96];
        if (rate <= 0.0) {
            std::snprintf(text, sizeof(text), "%s not declared", axis);
        } else if (!typical) {
            std::snprintf(text, sizeof(text), "%s %g", axis, rate);
        } else {
            const Range& r = typical->*range;
            std::snprintf(text, sizeof(text), "%s %g, typical %g to %g%s: %s", axis, rate, r.low, r.high, typical->open ? "+" : "",
                (rate < r.low) ? "under" : (!typical->open && rate > r.high) ? "over" : "within");
        }
        return std::string(text);
    };
    diagLog(heli, "[BMKHS] TURN RATES, class " + (rateClass.empty() ? std::string("not declared") : rateClass) + ", deg/s at full control: "
        + line("pitch", MAIN, &SimpleRotor::pitchRate, &Typical::pitch) + "; " + line("roll", MAIN, &SimpleRotor::rollRate, &Typical::roll)
        + "; " + line("yaw", TAIL, &SimpleRotor::yawRate, &Typical::yaw));
}

//Where a name is in a list, without regard to case; -1 when it is not there
static int findName(std::initializer_list<const char*> names, const std::string& name) {
    int index = 0;
    for (const char* candidate : names) {
        if (configSameName(candidate, name)) return index;
        ++index;
    }
    return -1;
}

void simpleRotorVariables(Heli& heli, const Config& config) {
    const int numSimpleRotors = static_cast<int>(getNumber(config, "numSimpleRotors"));
    std::vector<SimpleRotor> rotors;

    for (int i = 1; i <= numSimpleRotors; ++i) {
        char className[20];
        std::snprintf(className, sizeof(className), "SimpleRotor%02d", i);
        const Config& r = configPath(configPath(config, "SimpleRotors"), className);

        SimpleRotor rotor;

        //type and direction are named in the config, so nothing downstream assumes rotor 0 is
        //the main one or that every main turns the same way.
        rotor.type       = std::max(findName({"main", "tail", "propeller", "proprotor"}, getText(r, "type")), MAIN);
        rotor.dir        = configSameName(getText(r, "direction"), "cw") ? CW : CCW;
        rotor.damageRole = getText(r, "damageRole");
        //Where the rotor sits in the control scheme - declared, not inferred. -1 when not declared.
        rotor.position   = findName({"front", "rear", "left", "right", "top", "bottom"}, getText(r, "position"));

        rotor.numBlades           = getNumber(r, "numBlades");
        rotor.mastLength          = getNumber(r, "mastLength");
        rotor.gearRatio           = getNumber(r, "gearRatio");
        rotor.torqueTau           = getNumber(r, "torqueTau");
        rotor.bladeRadius         = getNumber(r, "bladeRadius");
        rotor.bladeChord          = getNumber(r, "bladeChord");
        rotor.bladeMass           = getNumber(r, "bladeMass");
        rotor.pitchFlapMin        = getNumber(r, "pitchFlapMin");
        rotor.pitchFlapMid        = getNumber(r, "pitchFlapMid");
        rotor.pitchFlapMax        = getNumber(r, "pitchFlapMax");
        rotor.rollFlapMin         = getNumber(r, "rollFlapMin");
        rotor.rollFlapMid         = getNumber(r, "rollFlapMid");
        rotor.rollFlapMax         = getNumber(r, "rollFlapMax");
        rotor.coneAngle           = getNumber(r, "coneAngle");
        rotor.gndEffValue         = getNumber(r, "gndEffValue");
        rotor.reacTqScalar        = getNumber(r, "reacTqScalar");
        rotor.autoTorque          = getNumber(r, "autoTorque");
        rotor.tandemPitchLiftCoef = getNumber(r, "tandemPitchLiftCoef");
        rotor.tandemYawLiftCoef   = getNumber(r, "tandemYawLiftCoef");
        rotor.lctTime             = getNumber(r, "lctTime");
        rotor.pitchRate           = getNumber(r, "pitchRate");
        rotor.rollRate            = getNumber(r, "rollRate");
        rotor.yawRate             = getNumber(r, "yawRate");

        const std::vector<double> pivot    = configNumbers(getArray(r, "pivot"));
        const std::vector<double> rotation = configNumbers(getArray(r, "rotation"));
        const auto entry = [](const std::vector<double>& values, std::size_t k) { return (k < values.size()) ? values[k] : 0.0; };
        rotor.pivot      = Vec3{entry(pivot, 0), entry(pivot, 1), entry(pivot, 2)};
        rotor.rotation   = {entry(rotation, 0), entry(rotation, 1), entry(rotation, 2)};
        rotor.controlMap = configRows<2>(getArray(r, "controlMap"));
        //{airspeed kt, value} rows - optional, held in m/s
        rotor.sideForceCorrection = configRows<2>(getArray(r, "sideForceCorrection"));
        for (std::array<double, 2>& row : rotor.sideForceCorrection) row[0] = row[0] * KNOTS_TO_MPS;
        //Autorotation torque, per fpm of descent - held per m/s
        rotor.autoTorque = rotor.autoTorque * MPS_TO_FPM;

        //Never-exceed speed, kts - optional, 180 when not declared; held in m/s
        rotor.vne = (isNumber(r, "vne") ? getNumber(r, "vne") : 180) * KNOTS_TO_MPS;

        //Authored grids, header row and all - the builder validates them and reports by name.
        //Header row in kt, held in m/s
        const auto headerInMetres = [](ConfigArray grid) {
            ConfigArray* header = grid.empty() ? nullptr : std::get_if<ConfigArray>(&grid[0].value);
            for (std::size_t cell = 0; header && cell < header->size(); ++cell) {
                if (double* value = std::get_if<double>(&(*header)[cell].value)) *value = *value * KNOTS_TO_MPS;
            }
            return grid;
        };
        const std::string named = "simple rotor " + std::to_string(i - 1) + " ";
        rotor.liftCoefTable = mathBuildInterpGrid(heli, headerInMetres(getArray(r, "liftCoefTable")), named + "liftCoefTable");
        rotor.dragCoefTable = mathBuildInterpGrid(heli, headerInMetres(getArray(r, "dragCoefTable")), named + "dragCoefTable");
        //The cyclic's, by collective and airspeed, each cell {-1 stick, +1 stick} - main rotors only. Held as a grid a side.
        //A cell that is not a pair is reported by the builder.
        if (rotor.type == MAIN) {
            const auto pairGrids = [&](const char* field) {
                const ConfigArray authored = headerInMetres(getArray(r, field));
                std::array<InterpGrid, 2> sides;
                for (std::size_t side = 0; side < 2; ++side) {
                    ConfigArray half = authored;
                    for (std::size_t row = 1; row < half.size(); ++row) {
                        ConfigArray* cells = std::get_if<ConfigArray>(&half[row].value);
                        for (std::size_t cell = 1; cells && cell < cells->size(); ++cell) {
                            const ConfigArray* pair = std::get_if<ConfigArray>(&(*cells)[cell].value);
                            const double* value = (pair && pair->size() == 2) ? std::get_if<double>(&(*pair)[side].value) : nullptr;
                            ConfigValue one;
                            if (value) one.value = *value; else one.value = std::string();
                            (*cells)[cell] = one;
                        }
                    }
                    sides[side] = mathBuildInterpGrid(heli, half, named + field + ", each cell {-1 stick, +1 stick}");
                }
                return sides;
            };
            rotor.rollLiftCoefTable  = pairGrids("rollLiftCoefTable");
            rotor.pitchLiftCoefTable = pairGrids("pitchLiftCoefTable");
        }

        //LCT schedule - tandem only, optional: built only where a rotor declares one. lctStroke is
        //the actuator's full travel, so lctTime sets its rate.
        const ConfigArray& lct = getArray(r, "lctSchedule");
        if (!lct.empty()) {
            rotor.lctSchedule = mathBuildInterpGrid(heli, lct, named + "lctSchedule");
            bool any = false;
            double highest = 0.0;
            double lowest  = 0.0;
            for (std::size_t row = 1; row < lct.size(); ++row) {
                const ConfigArray* cells = std::get_if<ConfigArray>(&lct[row].value);
                for (std::size_t cell = 1; cells && cell < cells->size(); ++cell) {
                    const double* value = std::get_if<double>(&(*cells)[cell].value);
                    if (!value) continue;
                    highest = any ? std::max(highest, *value) : *value;
                    lowest  = any ? std::min(lowest, *value) : *value;
                    any = true;
                }
            }
            rotor.lctStroke = highest - lowest;
        }

        rotors.push_back(std::move(rotor));
    }

    //The turn rates, deg/s: what the tables are tuned to at full control, and what a held key or full mouse travel asks
    const auto keyRate = [&](RateCommand& rateCommand, const char* kindName, int kind, const char* fieldName, double SimpleRotor::*field) {
        const double rate = rateOf(rotors, kind, field);
        if (rate <= 0.0) {
            utilConfigError(heli, std::string("[BMKHS] ROTOR CONFIG ERROR: the ") + kindName + " rotor's " + fieldName
                + " is missing. The keys and mouse do nothing on that axis.");
        }
        rateCommand.rateHold = rate;
        rateCommand.rateTap  = rate * RATECMD_TAP_SHARE;
    };
    keyRate(heli.input.rateCommandPitch, "main", MAIN, "pitchRate", &SimpleRotor::pitchRate);
    keyRate(heli.input.rateCommandRoll,  "main", MAIN, "rollRate",  &SimpleRotor::rollRate);
    keyRate(heli.input.rateCommandYaw,   "tail", TAIL, "yawRate",   &SimpleRotor::yawRate);
    reportRates(heli, rotors, getText(config, "rateClass"));
    heli.simpleRotors = std::move(rotors);
    //How the controls reach the rotors - conventional when not declared
    heli.controlScheme = std::max(findName({"conventional", "tandem", "coaxial", "tiltrotor", "compound"},
        getText(config, "controlScheme")), CONVENTIONAL);
    //{normal low, normal high, high rotor, maximum}
    heli.nrLimits = configNumbers(getArray(config, "nrLimits"));
    //Gross mass the rotor tables were fitted at, kg - 0 when not declared, and lift takes no weight adjustment
    heli.fitGrossMass = getNumber(config, "fitGrossMass");
    //Cyclic lift coefficients against collective - {scale at the floor, collective at the floor, collective at full}.
    //Empty when not declared, and they do not fade. Wheels declared without it is a config error.
    heli.cyclicFade = configNumbers(getArray(config, "cyclicFade"));
    if (heli.cyclicFade.size() != 3) {
        if (isClass(config, "Wheels")) {
            utilConfigError(heli, "[BMKHS] ROTOR CONFIG ERROR: Wheels declared but cyclicFade[] {scale at floor, collective"
                " at floor, collective at full} is missing. Cyclic authority does not fade.");
        }
        heli.cyclicFade.clear();
    }
    //Drivetrain drag - constant torque, as a fraction of each engine's 100% torque. 0 when not declared
    heli.drivetrainDrag = getNumber(config, "drivetrainDrag");

    //Live state - seeded because the torque filter and the transmission read these before
    //anything has written them.
    heli.simpleRotorRuntime.assign(heli.simpleRotors.size(), SimpleRotorRuntime{});
    for (std::size_t i = 0; i < heli.simpleRotors.size(); ++i) {
        //Per main rotor blade: failure mode and track error
        const SimpleRotor& rotor = heli.simpleRotors[i];
        if (rotor.type == MAIN) {
            heli.simpleRotorRuntime[i].bladeState.assign(static_cast<std::size_t>(std::max(rotor.numBlades, 0.0)), BladeState{});
        }
    }
}

}
