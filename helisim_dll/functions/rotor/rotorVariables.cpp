/* ----------------------------------------------------------------------------
Function: rotorVariables

Description:
    Loads the blade element rotors helisim_rotor.hpp declares and seeds what
    they carry. Without its root angles, hinge offsets or droop stops the rotor
    does nothing, and that is said where it is the rotor chosen.

Parameters:
    heli   - The helicopter [Heli]
    config - The aircraft's class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

#include "functions/core/core.hpp"
#include "functions/rotor/rotor.hpp"

namespace bmkhs {

void rotorVariables(Heli& heli, const Config& config) {
    const std::size_t numRotors = static_cast<std::size_t>(std::max(getNumber(config, "numRotors"), 0.0));

    //One rotor's entry in an array
    const auto number = [&config](const char* name, std::size_t i) {
        const std::vector<double> values = configNumbers(getArray(config, name));
        return (i < values.size()) ? values[i] : 0.0;
    };
    const auto text = [&config](const char* name, std::size_t i) {
        const ConfigArray& values = getArray(config, name);
        const std::string* value  = (i < values.size()) ? std::get_if<std::string>(&values[i].value) : nullptr;
        return value ? *value : std::string();
    };
    const auto row = [&config](const char* name, std::size_t i) {
        const auto rows = configRows<3>(getArray(config, name));
        return (i < rows.size()) ? rows[i] : std::array<double, 3>{};
    };

    heli.rotors.clear();
    for (std::size_t i = 0; i < numRotors; ++i) {
        Rotor r;
        const std::array<double, 3> pivot = row("rotorPivot", i);
        r.pivot          = Vec3{pivot[0], pivot[1], pivot[2]};
        r.rotation       = row("rotorRotation", i);
        r.type           = static_cast<int>(number("rotorType", i));
        r.dir            = static_cast<int>(number("rotorDirection", i));
        r.numBlades      = static_cast<int>(number("rotorNumBlades", i));
        r.mastLength     = number("rotorMastLength", i);
        r.gearRatio      = number("rotorGearRatio", i);
        r.delta3         = number("rotorDelta3", i);
        r.airfoil        = text("rotorAirfoil", i);
        r.bladeLength    = number("rotorBladeLength", i);
        r.bladeChord     = number("rotorBladeChord", i);
        r.bladeRootAngle = number("rotorBladeRootAngle", i);
        r.bladeTwist     = number("rotorBladeTwist", i);
        r.bladeMass      = number("rotorBladeMass", i);
        r.hingeOffset    = number("rotorHingeOffset", i);
        r.droopAngle     = number("rotorDroopAngle", i);
        r.pitchMin = number("rotorPitchMin", i);  r.pitchMid = number("rotorPitchMid", i);  r.pitchMax = number("rotorPitchMax", i);
        r.rollMin  = number("rotorRollMin", i);   r.rollMid  = number("rotorRollMid", i);   r.rollMax  = number("rotorRollMax", i);
        r.collMin  = number("rotorCollMin", i);   r.collMid  = number("rotorCollMid", i);   r.collMax  = number("rotorCollMax", i);
        //Arma's hitpoints are held in lower case (armaDamage)
        r.hitPoint = text("rotorHitPoint", i);
        for (char& c : r.hitPoint) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (r.type == MAIN) {
            r.groundEffect     = getNumber(config, "rotorGroundEffect");
            r.torqueCorrection = configRows<2>(getArray(config, "rotorTorqueCorrection"));
            for (std::array<double, 2>& row : r.torqueCorrection) row[0] = row[0] * KNOTS_TO_MPS;
            r.sideForceCorrection = configRows<2>(getArray(config, "rotorSideForceCorrection"));
            for (std::array<double, 2>& row : r.sideForceCorrection) row[0] = row[0] * KNOTS_TO_MPS;
        }
        heli.rotors.push_back(std::move(r));
    }

    //Sized as fn_rotorVariables sizes them: the running state is handed over array by array (coreCarried)
    RotorState& state = heli.rotorState;
    state = RotorState{};
    for (const double droop : configNumbers(getArray(config, "rotorDroopAngle"))) {
        //A main rotor starts on its droop stop
        state.rotorCone.push_back(-droop);
        state.rotorConeRate.push_back(0.0);
    }
    for (const double blades : configNumbers(getArray(config, "rotorNumBlades"))) {
        const std::size_t count = static_cast<std::size_t>(std::max(blades, 0.0));
        state.rotorFlap.push_back({});
        state.rotorFeather.push_back({});
        state.rotorReactionTorque.push_back(0.0);
        state.rotorInducedFlow.emplace_back(count, 5.0);        //a guess to start from
        state.rotorFlapMoment.emplace_back(count, 0.0);
        state.rotorBladeAzimuth.emplace_back(count, 0.0);
    }

    //Without any of them the rotor does nothing - rotorUpdate
    std::string missing;
    for (const char* name : {"rotorBladeRootAngle", "rotorHingeOffset", "rotorDroopAngle", "rotorNumBlades"}) {
        if (getArray(config, name).size() < numRotors) missing += (missing.empty() ? "" : ", ") + std::string(name);
    }
    //The torque and thrust go in the simple rotors' places, which the drivetrain reads
    if (heli.simpleRotorRuntime.size() < numRotors) missing += (missing.empty() ? "" : ", ") + std::string("a simple rotor for each");
    heli.rotorConfigured = numRotors > 0 && missing.empty();
    if (coreSettings().rotorModel == 1 && !heli.rotorConfigured) {
        utilConfigError(heli, "[BMKHS] ROTOR CONFIG ERROR: helisim_rotor.hpp is missing "
            + (missing.empty() ? std::string("numRotors") : missing) + ". The BET rotor does nothing.");
    }
}

}
