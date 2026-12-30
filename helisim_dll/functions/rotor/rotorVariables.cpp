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
        rotor.pitchMin = getNumber(r, "pitchMin");  rotor.pitchMid = getNumber(r, "pitchMid");  rotor.pitchMax = getNumber(r, "pitchMax");
        rotor.rollMin  = getNumber(r, "rollMin");   rotor.rollMid  = getNumber(r, "rollMid");   rotor.rollMax  = getNumber(r, "rollMax");
        rotor.collMin  = getNumber(r, "collMin");   rotor.collMid  = getNumber(r, "collMid");   rotor.collMax  = getNumber(r, "collMax");
        //Arma's hitpoints are held in lower case (armaDamage)
        rotor.hitPoint = getText(r, "hitPoint");
        for (char& ch : rotor.hitPoint) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        if (rotor.type == MAIN) {
            rotor.groundEffect = getNumber(r, "groundEffect");
            //{airspeed kt, value} rows - optional, held in m/s
            rotor.torqueCorrection    = configRows<2>(getArray(r, "torqueCorrection"));
            rotor.sideForceCorrection = configRows<2>(getArray(r, "sideForceCorrection"));
            for (std::array<double, 2>& row : rotor.torqueCorrection)    row[0] = row[0] * KNOTS_TO_MPS;
            for (std::array<double, 2>& row : rotor.sideForceCorrection) row[0] = row[0] * KNOTS_TO_MPS;
        }
        for (const char* name : {"numBlades", "bladeRootAngle", "hingeOffsetRatio", "droopAngle"}) {
            if (!isNumber(r, name)) lacks("rotor " + std::to_string(i) + " " + name);
        }
        heli.rotors.push_back(std::move(rotor));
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
        state.rotorFlapMoment.emplace_back(count, 0.0);
        state.rotorBladeAzimuth.emplace_back(count, 0.0);
    }

    //The torque and thrust go in the simple rotors' places, which the drivetrain reads
    if (heli.simpleRotorRuntime.size() < heli.rotors.size()) lacks("a simple rotor for each");
    heli.rotorConfigured = numRotors > 0 && missing.empty();
    if (coreSettings().rotorModel == 1 && !heli.rotorConfigured) {
        utilConfigError(heli, "[BMKHS] ROTOR CONFIG ERROR: helisim_rotor.hpp is missing "
            + (missing.empty() ? std::string("numRotors") : missing) + ". The BET rotor does nothing.");
    }
}

}