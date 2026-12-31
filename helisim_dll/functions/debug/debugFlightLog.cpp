/* ----------------------------------------------------------------------------
Function: debugFlightLog

Description:
    With the flight log on, writes the flight to Core's log 10 times a second
    as comma-separated BMKHSLOG lines. A BMKHSLOG_HDR line names the columns,
    once per aircraft and whenever the log is switched on.

    The columns are fn_debugFlightLog's, in its order. A column whose state
    Core does not keep - a group not ported yet, or the sim's own - is blank.
    Each control scheme's input is Core's for the axis that scheme has, blank
    for the others. A row is one line: the SQF splits them only because the
    RPT cuts long lines.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/debug/debug.h"

#include "functions/core/core.h"

#include <algorithm>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "functions/core/core.hpp"

namespace bmkhs {

namespace {

//The SQF's toFixed
std::string fixed(double value, int places) {
    char text[64];
    std::snprintf(text, sizeof(text), "%.*f", places, value);
    return text;
}

std::string flag(bool value) {
    return value ? "1" : "0";
}

std::string joined(const std::vector<std::string>& items, const std::string& separator) {
    std::string text;
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (i > 0) text += separator;
        text += items[i];
    }
    return text;
}

std::string vectorFixed(const Vec3& v, double scale, int places) {
    return joined({fixed(v.x * scale, places), fixed(v.y * scale, places), fixed(v.z * scale, places)}, "|");
}

const char* cyclicSchemeName(CyclicScheme scheme) {
    switch (scheme) {
        case CyclicScheme::hotasGamepad: return "hotasGamepad";
        case CyclicScheme::mouse:        return "mouse";
        default:                         return "kb";
    }
}

const char* pedalSchemeName(PedalScheme scheme) {
    switch (scheme) {
        case PedalScheme::hotas: return "hotas";
        case PedalScheme::mouse: return "mouse";
        default:                 return "kbGamepad";
    }
}

const char* regimeName(AutoPedalRegime regime) {
    switch (regime) {
        case AutoPedalRegime::ntt:  return "ntt";
        case AutoPedalRegime::aero: return "aero";
        case AutoPedalRegime::taxi: return "taxi";
        default:                    return "hdg";
    }
}

const char* engStateName(EngState state) {
    switch (state) {
        case EngState::starting: return "STARTING";
        case EngState::on:       return "ON";
        default:                 return "OFF";
    }
}

}

//Every force generator's rows this frame, summed per generator (a rotor's blades together):
//name:Fx|Fy|Fz|Mx|My|Mz, model space N and Nm about the center of mass
std::string debugForces(const Heli& heli) {
    std::vector<std::string> names;
    std::vector<std::pair<Vec3, Vec3>> sums;
    for (const ForceRow& row : heli.dbgForces) {
        const std::string name = row.name.substr(0, row.name.find(" blade"));
        const auto at = std::find(names.begin(), names.end(), name);
        std::size_t i = static_cast<std::size_t>(at - names.begin());
        if (at == names.end()) {
            names.push_back(name);
            sums.push_back({Vec3{}, Vec3{}});
        }
        sums[i].first  = sums[i].first + row.force;
        sums[i].second = sums[i].second + vectorCrossProduct(row.arm, row.force);
    }
    std::vector<std::string> forceItems;
    for (std::size_t i = 0; i < names.size(); ++i) {
        const Vec3& f = sums[i].first;
        const Vec3& m = sums[i].second;
        forceItems.push_back(names[i] + ":" + joined({fixed(f.x, 0), fixed(f.y, 0), fixed(f.z, 0), fixed(m.x, 0), fixed(m.y, 0), fixed(m.z, 0)}, "|"));
    }
    return joined(forceItems, ";");
}

void debugFlightLog(Heli& heli) {
    if (!coreSettings().flightLog) {
        heli.flightLogHdr = false;
        return;
    }
    const double time = coreMission().missionTime;
    if (time < heli.flightLogLast + 0.1) return;
    heli.flightLogLast = time;

    const State& state             = heli.state;
    const Environment& environment = heli.environment;
    const Input& input             = heli.input;
    const Fmc& fmc                 = heli.fmc;
    const Settings& settings       = coreSettings();

    //The flight director's targets, the damage roles and the systems' variables add columns as the SQF
    //builds them - none until those groups are ported
    const std::vector<std::string> cols = {
        "t", "id", "type",
        "kts", "gsKts", "altFt", "radAltFt", "baroAltFt", "fatC", "pressHpa", "rho", "dewC", "windKts", "windFrom", "gustKts", "rainMmH", "rainC",
        "vsFpm", "pitch", "bank", "hdg", "betaG", "betaDeg",
        "pRateDps", "rRateDps", "yRateDps", "angAcc", "loadFactorG",
        "tq1", "tq2", "np1", "np2", "nr",
        "cyc", "cycLR", "pedal", "coll", "ftPitch", "ftRoll", "ftYaw", "pedalInL", "pedalInR",
        "pitchScheme", "rollScheme", "pedalScheme",
        "kbPitch", "kbRoll", "kbGamepadPedal", "hotasGamepadPitch", "hotasGamepadRoll", "hotasPedal",
        "mousePitch", "mouseRoll", "mousePedal",
        "sasP", "sasR", "sasY", "attP", "attR", "hdgY", "altC", "mixP", "mixR", "mixY",
        "sasAv", "attAv", "altAv", "hdgAv", "fdAv",
        "attOn", "attSub", "altOn", "altSub", "hdgOn", "hdgSub", "ftInt",
        "apOn", "apMode", "apHdgSet", "apHdg", "apPos",
        "rcPitchOn", "rcPitchRest", "rcPitchRef", "rcPitchCmd", "rcRollOn", "rcRollRest", "rcRollRef", "rcRollCmd", "rcYawOn", "rcYawCmd",
        "atMode", "atSpdKts", "atCyc", "atRoll",
        "pcState", "pcFpm", "pcRoom",
        "fdModes", "fdFpm", "fdWantPitch", "fdWantBank", "fdTqRoom",
        "engOn", "engState", "engOverspeed", "engTqTimer", "massKg", "com", "bc", "stabDeg", "rigidBody", "fps", "steps", "stepMs",
        "coreMs", "controlMs", "physicsMs", "frameMs", "gameMs",
        "stateMs", "fuelMassMs", "enginesMs", "systemsMs", "rotorsMs", "surfacesMs", "wheelsMs", "rigidBodyMs",
        "effectsMs", "displaysMs", "logMs", "readoutMs", "packMs", "core", "dllPackMs", "dllCallMs", "dllUnpackMs", "forces"
    };
    if (!heli.flightLogHdr) {
        heli.flightLogHdr = true;
        diagLog(heli, "BMKHSLOG_HDR," + joined(cols, ","));
    }

    const auto engine = [&heli](std::size_t i) -> const EngineRuntime* {
        return (i < heli.engineRuntime.size()) ? &heli.engineRuntime[i] : nullptr;
    };
    const auto engPct = [&engine](std::size_t i, bool torque) {
        const EngineRuntime* e = engine(i);
        return fixed(e ? (torque ? e->engPctTq : e->engPctNp) : 0.0, 3);
    };

    //Every control scheme's own cyclic and pedal, whichever scheme has the axis: + forward, + left, + right pedal
    const auto pitchIn = [&input](CyclicScheme scheme) { return fixed(input.pitchBinds.of(scheme).position(), 3); };
    const auto rollIn  = [&input](CyclicScheme scheme) { return fixed(input.rollBinds.of(scheme).position(), 3); };
    const auto pedalIn = [&input](PedalScheme scheme) { return fixed(input.pedalBinds.of(scheme).position(), 3); };

    std::vector<std::string> engStates, overspeeds;
    for (const EngineRuntime& e : heli.engineRuntime) {
        engStates.push_back(engStateName(e.engState));
        overspeeds.push_back(flag(e.engineOverspeed));
    }

    const std::string blank;
    const std::vector<std::string> row = {
        fixed(time, 2), blank, blank,
        fixed(state.velModelSpace.y * MPS_TO_KNOTS, 1),
        fixed(state.gndSpeed * MPS_TO_KNOTS, 1),
        fixed(heli.sim.posASL.z * METERS_TO_FEET, 1),
        fixed(state.radAlt * METERS_TO_FEET, 1),
        //Pressure altitude and FAT as the environment solves them - already ft and deg C
        fixed(environment.barAlt, 1), fixed(environment.fat, 1),
        //The air there: pressure hPa, density kg/m3, dew point deg C, the steady wind, kt and the deg it blows from, and the gust on it, kt east|north|up
        fixed(environment.pressure, 1), fixed(environment.rho, 4), fixed(environment.dewPoint, 1),
        fixed(environment.windSpeed * MPS_TO_KNOTS, 1), fixed(environment.windDirFrom, 0),
        vectorFixed(environment.velGustWorldSpace, MPS_TO_KNOTS, 1),
        //The rain: its rate, mm/h, and what it has taken off the FAT here, deg C
        fixed(weather.envRainRate, 1), fixed(environment.rainCooling, 1),
        fixed(state.velClimb * MPS_TO_FPM, 0),
        fixed(heli.sim.pitch, 2), fixed(heli.sim.bank, 2), fixed(heli.sim.direction, 2),
        fixed(state.aero_beta_g, 3), fixed(state.aero_beta_deg, 2),
        fixed(deg(state.angVelModelSpace.x), 2), fixed(deg(state.angVelModelSpace.y), 2), fixed(deg(state.angVelModelSpace.z), 2),
        //Angular acceleration this frame, deg/s2 model space x|y|z - against the moments in forces
        vectorFixed(Vec3{deg(state.angAccModelSpace.x), deg(state.angAccModelSpace.y), deg(state.angAccModelSpace.z)}, 1.0, 1),
        //Load factor, g along the airframe's up axis
        fixed(state.loadFactor.z, 2),
        engPct(0, true), engPct(1, true), engPct(0, false), engPct(1, false), fixed(state.rtrRpm, 3),
        fixed(input.cyclicFwdAft, 3), fixed(input.cyclicLeftRight, 3), fixed(input.pedalLeftRight, 3), fixed(input.collectiveOutput, 3),
        fixed(fmc.forceTrimPosPitch, 3), fixed(fmc.forceTrimPosRoll, 3), fixed(fmc.forceTrimPosYaw, 3),
        //The left and right of the scheme that has the pedals
        fixed(input.pedalBinds.of(input.pedalScheme).minus, 3), fixed(input.pedalBinds.of(input.pedalScheme).plus, 3),
        //The control scheme that has each axis: kb / hotasGamepad / mouse - the pedal's, kbGamepad / hotas / mouse
        cyclicSchemeName(input.pitchScheme), cyclicSchemeName(input.rollScheme), pedalSchemeName(input.pedalScheme),
        pitchIn(CyclicScheme::kb), rollIn(CyclicScheme::kb), pedalIn(PedalScheme::kbGamepad),
        pitchIn(CyclicScheme::hotasGamepad), rollIn(CyclicScheme::hotasGamepad), pedalIn(PedalScheme::hotas),
        pitchIn(CyclicScheme::mouse), rollIn(CyclicScheme::mouse), pedalIn(PedalScheme::mouse),
        fixed(fmc.fmcSasPitchOut, 3), fixed(fmc.fmcSasRollOut, 3), fixed(fmc.fmcSasYawOut, 3),
        fixed(fmc.fmcAttHoldCycPitchOut, 3), fixed(fmc.fmcAttHoldCycRollOut, 3),
        fixed(fmc.fmcHdgHoldPedalYawOut, 3), fixed(fmc.fmcAltHoldCollOut, 3),
        fixed(fmc.mixPitchOut, 3), fixed(fmc.mixRollOut, 3), fixed(fmc.mixYawOut, 3),
        flag(fmc.fmcSasAvail), flag(fmc.fmcAttHoldAvail), blank, blank, blank,
        flag(fmc.attHoldActive), blank, blank, blank, blank, blank,
        flag(fmc.forceTrimInterupted),
        //Auto pedal: on, regime (hdg / ntt / aero / taxi), hover heading captured, that heading, the foot's pedal
        flag(settings.autoPedal && input.pedalScheme != PedalScheme::hotas), regimeName(input.autoPedalRegime),
        flag(input.autoPedalHdgSet), fixed(input.autoPedalHdg, 1), fixed(input.autoPedalPos, 3),
        //Rate command: on, resting, attitude held (deg), rate asked (deg/s)
        flag(input.rateCommandPitch.on), flag(input.rateCommandPitch.rest), fixed(input.rateCommandPitch.ref, 2),
        fixed(input.rateCommandPitch.rate, 2),
        flag(input.rateCommandRoll.on), flag(input.rateCommandRoll.rest), fixed(input.rateCommandRoll.ref, 2),
        fixed(input.rateCommandRoll.rate, 2),
        flag(input.rateCommandYaw.on), fixed(input.rateCommandYaw.rate, 2),
        //Auto taxi - not ported
        blank, blank, blank, blank,
        //Proportional collective: state, the climb it asks for (fpm), room to the nearest continuous limit (1 clear, 0 on it)
        propCollStateName(input.propCollState), fixed(input.propCollCmd * MPS_TO_FPM, 0), fixed(input.propCollRoom, 3),
        //The flight director - not ported
        blank, blank, blank, blank, blank,
        flag(heli.sim.isEngineOn), joined(engStates, "|"), joined(overspeeds, "|"), blank,
        //LCT position per rotor, deg
        //Mass and CoM, model space m x|y|z
        fixed(heli.sim.mass, 0), vectorFixed(heli.sim.centerOfMass, 1.0, 3), blank,
        fixed(heli.stabilatorPosition, 2),
        //Core's rigid body is turning the aircraft this frame
        flag(heli.rigidBody.rigidBodyActive),
        //The frame rate - the sim's
        blank,
        //The steps Core worked the last frame in, and how long each covered, ms of flight
        std::to_string(state.frameSteps), fixed(state.deltaTime * 1000.0, 1),
        //The frame cost tally, Core's parts and the pack's - the sim's, and not ported
        blank, blank, blank, blank, blank,
        blank, blank, blank, blank, blank, blank, blank, blank,
        blank, blank, blank, blank, blank,
        "DLL", blank, blank, blank,
        debugForces(heli)
    };

    diagLog(heli, "BMKHSLOG," + joined(row, ","));
}

}
