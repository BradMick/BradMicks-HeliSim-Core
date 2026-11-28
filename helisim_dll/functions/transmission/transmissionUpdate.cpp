/* ----------------------------------------------------------------------------
Function: transmissionUpdate

Description:
    The drivetrain, lumped at the engine shaft: the engines' torque through
    their freewheels against what the rotors ask and the drivetrain's own
    drag, and the rotor brake.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing. Publishes xmsnOutputRpm and xmsnDeltaRpm.
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

#include <algorithm>
#include <numbers>

#include "functions/core/core.hpp"

namespace bmkhs {

void transmissionUpdate(Heli& heli) {
    //Every rotor is on the same drivetrain, each referred through its OWN gear ratio.
    double jEng = 0.0;
    for (std::size_t i = 0; i < heli.simpleRotors.size(); ++i) {
        const double gr = heli.simpleRotors[i].gearRatio;
        if (gr > 0.0) jEng += heli.simpleRotorRuntime[i].rtrMoi / (gr * gr);
    }
    double outputRpm = heli.xmsnOutputRpm;

    double totTq = 0.0;
    for (const SimpleRotorRuntime& rotor : heli.simpleRotorRuntime) totTq += rotor.reqEngTorque;

    //Only an engaged freewheel drives the rotor - a decoupled turbine turns nothing.
    double engInputTq = 0.0;
    for (const EngineRuntime& engine : heli.engineRuntime) {
        if (engine.engClutch) engInputTq += engine.engOutputTq;
    }

    //Drivetrain drag - gearboxes, shafting and accessories. Constant torque at the engine shaft; it
    //only resists, so a stopped drivetrain stays stopped until the drive overcomes it.
    double dragTq = 0.0;
    for (const Engine& engine : heli.engines) dragTq += engine.refTq * heli.drivetrainDrag;
    if (outputRpm <= 0.0) dragTq = std::min(dragTq, std::max(engInputTq - totTq, 0.0));
    totTq += dragTq;

    // Lumped at the engine shaft, dimensionally correct and framerate-independent:
    //   alpha = tau_net / J_eng           [rad/s^2]
    //   J_eng = J_rotor / GR^2            (rotor inertia referred to engine shaft)
    //   d(rpm) = alpha * dt * (60 / 2pi)  (rad/s -> rpm over the frame)
    const double deltaTime = heli.state.deltaTime;
    const double alpha     = (jEng == 0.0) ? 0.0 : (engInputTq - totTq) / jEng;
    double deltaRpm        = alpha * deltaTime * (60.0 / (2.0 * std::numbers::pi));

    if (outputRpm < 0.0) {
        outputRpm = 0.0;
    } else {
        outputRpm = outputRpm + deltaRpm;
    }

    //The rotor brake. It will not act above ROTOR_BRAKE_MAX_NR - the switch moves and the crew
    //gets the caution, but the system refuses to apply it, so there is nothing to damage. Below
    //that, BRAKE drags the rotor down over ROTOR_BRAKE_STOP_SEC and LOCK holds it at zero, which
    //is what makes a locked-rotor start work: Nr reads 0 while the engines run and Np is normal.
    const double brakePos  = heli.rotorBrakeVal;
    //20900 where the aircraft has no engine to give it, as the SQF reads it
    const double designRpm = heli.engines.empty() ? 20900.0 : heli.engDesignRpm;

    //The brake coming off is the only thing that clears the locked-rotor start latch.
    if (brakePos == 0) heli.systems.rtrBrkStartLatch = false;
    if (brakePos >= 1 && outputRpm < (designRpm * ROTOR_BRAKE_MAX_NR)) {
        if (brakePos >= 2) {
            outputRpm = 0.0;
            deltaRpm  = 0.0;
        } else {
            outputRpm = std::max(outputRpm - ((designRpm / ROTOR_BRAKE_STOP_SEC) * deltaTime), 0.0);
        }
    }

    heli.xmsnOutputRpm = outputRpm;
    heli.xmsnDeltaRpm  = deltaRpm;
}

}
