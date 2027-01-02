/* ----------------------------------------------------------------------------
Function: rotorVariables

Description:
    Loads the blade element rotors helisim_rotor.hpp declares and seeds what
    they carry, their fields named for the config's own properties. Without its
    blades, root angle, hinge offset or droop stop the rotor does nothing, and
    that is said where it is the rotor chosen.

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

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

//The first rotor of a kind's field; 0 where there is none
static double rateOf(const std::vector<Rotor>& rotors, int kind, double Rotor::*field) {
    for (const Rotor& rotor : rotors) if (rotor.type == kind) return rotor.*field;
    return 0.0;
}

//The control that gives no blade angle on a straight range from min to max
static double levelAt(double min, double max) {
    return (max <= min) ? 0.0 : std::clamp(-(min + max) / (max - min), -1.0, 1.0);
}

void rotorVariables(Heli& heli, const Config& config) {
    const int numRotors = static_cast<int>(std::max(getNumber(config, "numRotors"), 0.0));

    //Without any of them the rotor does nothing - rotorUpdate
    std::string missing;
    const auto lacks = [&missing](const std::string& what) { missing += (missing.empty() ? "" : ", ") + what; };

    heli.rotors.clear();
    for (int i = 1; i <= numRotors; ++i) {
        char className[12];
        std::snprintf(className, sizeof(className), "Rotor%02d", i);
        const Config& r = configPath(configPath(config, "Rotors"), className);

        Rotor rotor;
        rotor.type = configSameName(getText(r, "type"), "tail") ? TAIL : MAIN;
        rotor.dir  = configSameName(getText(r, "direction"), "cw") ? CW : CCW;

        const auto pivot    = configNumbers(getArray(r, "pivot"));
        const auto rotation = configNumbers(getArray(r, "rotation"));
        const auto entry    = [](const std::vector<double>& values, std::size_t k) { return (k < values.size()) ? values[k] : 0.0; };
        rotor.pivot            = Vec3{entry(pivot, 0), entry(pivot, 1), entry(pivot, 2)};
        rotor.rotation         = {entry(rotation, 0), entry(rotation, 1), entry(rotation, 2)};
        rotor.numBlades        = static_cast<int>(getNumber(r, "numBlades"));
        rotor.mastLength       = getNumber(r, "mastLength");
        rotor.gearRatio        = getNumber(r, "gearRatio");
        rotor.delta3           = getNumber(r, "delta3");
        rotor.airfoil          = getText(r, "airfoil");
        rotor.bladeRadius      = getNumber(r, "bladeRadius");
        rotor.bladeChord       = getNumber(r, "bladeChord");
        rotor.bladeRootAngle   = getNumber(r, "bladeRootAngle");
        rotor.bladeTwist       = getNumber(r, "bladeTwist");
        rotor.bladeMass        = getNumber(r, "bladeMass");
        rotor.hingeOffsetRatio = getNumber(r, "hingeOffsetRatio");
        rotor.droopAngle       = getNumber(r, "droopAngle");
        //Never-exceed speed, kt - optional, 180 when not declared; held in m/s
        rotor.vne              = (isNumber(r, "vne") ? getNumber(r, "vne") : 180.0) * KNOTS_TO_MPS;
        rotor.pitchRate        = getNumber(r, "pitchRate");
        rotor.rollRate         = getNumber(r, "rollRate");
        rotor.yawRate          = getNumber(r, "yawRate");
        rotor.damageRole       = getText(r, "damageRole");
        rotor.pitchMin = getNumber(r, "pitchMin");  rotor.pitchMax = getNumber(r, "pitchMax");
        rotor.rollMin  = getNumber(r, "rollMin");   rotor.rollMax  = getNumber(r, "rollMax");
        rotor.collMin  = getNumber(r, "collMin");   rotor.collMax  = getNumber(r, "collMax");
        if (rotor.type == MAIN) {
            rotor.groundEffect = getNumber(r, "groundEffect");
            //{airspeed kt, value} rows - optional, held in m/s
            rotor.torqueCorrection    = configRows<2>(getArray(r, "torqueCorrection"));
            rotor.sideForceCorrection = configRows<2>(getArray(r, "sideForceCorrection"));
            if (isNumber(r, "sideForceHeight")) rotor.sideForceHeight = getNumber(r, "sideForceHeight");
            for (std::array<double, 2>& row : rotor.torqueCorrection)    row[0] = row[0] * KNOTS_TO_MPS;
            for (std::array<double, 2>& row : rotor.sideForceCorrection) row[0] = row[0] * KNOTS_TO_MPS;
        }
        //Equal strips along the span, at least one. Each acts where its lift does with the air's speed rising from the mast: 75% for a whole blade
        const int numElements = static_cast<int>(std::max(getNumber(r, "numElements"), 1.0));
        for (int e = 0; e < numElements; ++e) {
            const double in  = static_cast<double>(e) / numElements;
            const double out = static_cast<double>(e + 1) / numElements;
            BladeElement element;
            element.span        = out - in;
            element.spanSquared = (out * out) - (in * in);
            element.spanCubed   = (out * out * out) - (in * in * in);
            const double at     = 0.75 * ((out * out * out * out) - (in * in * in * in)) / element.spanCubed;
            element.radius      = rotor.bladeRadius * at;
            element.chord       = rotor.bladeChord;
            element.twist       = rotor.bladeTwist * at;
            rotor.elements.push_back(element);
        }
        for (const char* name : {"numBlades", "bladeRootAngle", "hingeOffsetRatio", "droopAngle"}) {
            if (!isNumber(r, name)) lacks("rotor " + std::to_string(i) + " " + name);
        }
        //The vertical fins, as the wings have them
        for (const Wing& wing : heli.wings) {
            if (rotor.type == TAIL && configSameName(wing.name.substr(0, 11), "verticalFin") && !wing.elements.empty()) rotor.finArea += wing.elements[0].area;
        }
        heli.rotors.push_back(std::move(rotor));
    }

    //Where the cyclic leaves the blades level: on a straight push rod that is not the middle of its travel. The trim rests there on the
    //ground and when it is reset
    heli.cyclicNeutral = {};
    for (const Rotor& rotor : heli.rotors) {
        if (rotor.type != MAIN) continue;
        //The roll range is right +, the stick left +
        heli.cyclicNeutral = {levelAt(rotor.pitchMin, rotor.pitchMax), -levelAt(rotor.rollMin, rotor.rollMax)};
        break;
    }
    //A new aircraft's trim; one handed over has its own. A stick with no spring stays where the hand leaves it: no trim
    if (!coreSettings().springlessCyclic && heli.fmc.forceTrimPosPitch == 0.0 && heli.fmc.forceTrimPosRoll == 0.0) {
        heli.fmc.forceTrimPosPitch = heli.cyclicNeutral[0];
        heli.fmc.forceTrimPosRoll  = heli.cyclicNeutral[1];
    }

    //The turn rates, deg/s: what a held key or full mouse travel asks
    const auto keyRate = [&](RateCommand& rateCommand, const char* kindName, int kind, const char* fieldName, double Rotor::*field) {
        const double rate = rateOf(heli.rotors, kind, field);
        if (rate <= 0.0) {
            utilConfigError(heli, std::string("[BMKHS] ROTOR CONFIG ERROR: the ") + kindName + " rotor's " + fieldName
                + " is missing. The keys and mouse do nothing on that axis.");
        }
        rateCommand.rateHold = rate;
        rateCommand.rateTap  = rate * RATECMD_TAP_SHARE;
    };
    keyRate(heli.input.rateCommandPitch, "main", MAIN, "pitchRate", &Rotor::pitchRate);
    keyRate(heli.input.rateCommandRoll,  "main", MAIN, "rollRate",  &Rotor::rollRate);
    keyRate(heli.input.rateCommandYaw,   "tail", TAIL, "yawRate",   &Rotor::yawRate);
    //{normal low, normal high, high rotor, maximum}
    heli.nrLimits = configNumbers(getArray(config, "nrLimits"));
    //Cyclic against collective - {scale at the floor, collective at the floor, collective at full}.
    //Empty when not declared, and they do not fade. Wheels declared without it is a config error.
    heli.cyclicFade = configNumbers(getArray(config, "cyclicFade"));
    if (heli.cyclicFade.size() != 3) {
        if (isClass(config, "Wheels")) {
            utilConfigError(heli, "[BMKHS] ROTOR CONFIG ERROR: Wheels declared but cyclicFade[] {scale at floor, collective"
                " at floor, collective at full} is missing. Cyclic authority does not fade.");
        }
        heli.cyclicFade.clear();
    }

    //What the drivetrain, the gauges and the damage read
    heli.rotorRuntime.assign(heli.rotors.size(), RotorRuntime{});
    for (std::size_t i = 0; i < heli.rotors.size(); ++i) {
        //Per main rotor blade: failure mode and track error
        const Rotor& rotor = heli.rotors[i];
        if (rotor.type == MAIN) heli.rotorRuntime[i].bladeState.assign(static_cast<std::size_t>(std::max(rotor.numBlades, 0)), BladeState{});
    }

    //Sized as fn_rotorVariables sizes them: the running state is handed over array by array (coreCarried)
    RotorState& state = heli.rotorState;
    state = RotorState{};
    for (const Rotor& rotor : heli.rotors) {
        const std::size_t count = static_cast<std::size_t>(std::max(rotor.numBlades, 0));
        //A main rotor starts on its droop stop
        state.rotorCone.push_back(-rotor.droopAngle);
        state.rotorConeRate.push_back(0.0);
        state.rotorFlap.push_back({});
        state.rotorFeather.push_back({});
        state.rotorReactionTorque.push_back(0.0);
        state.rotorInducedFlow.emplace_back(count, 5.0);        //a guess to start from
        state.rotorElementFlow.emplace_back(count * rotor.elements.size(), 5.0);
        state.rotorFlapMoment.emplace_back(count, 0.0);
        state.rotorBladeAzimuth.emplace_back(count, 0.0);
    }

    heli.rotorConfigured = numRotors > 0 && missing.empty();
    if (!heli.rotorConfigured) {
        utilConfigError(heli, "[BMKHS] ROTOR CONFIG ERROR: helisim_rotor.hpp is missing "
            + (missing.empty() ? std::string("numRotors") : missing) + ". The rotors do nothing.");
    }
}

}