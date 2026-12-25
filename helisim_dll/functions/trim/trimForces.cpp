/* ----------------------------------------------------------------------------
Function: trimForces

Description:
    One run of the flight model at a trim's controls, for the trim solve: the
    collective, and the cyclic and pedal trim with the stick and pedals centred
    on it. It runs on a copy of the aircraft, so the aircraft is left as it was.
    The torque is the rotors' demand, unfiltered, and the drivetrain's drag, as
    the transmission sums them, over the running engines' 100% torque.

Parameters:
    heli     - The helicopter [Heli]
    controls - {collective, cyclic pitch trim, cyclic roll trim, pedal trim} [TrimControls]

Returns:
    The force and its moment about the center of mass, model space, the torque, each rotor's
    demand, and where the stabilator's schedule has it [TrimForces]
---------------------------------------------------------------------------- */
#include "functions/trim/trim.h"

#include "functions/core/core.h"
#include "functions/input/input.h"

namespace bmkhs {

TrimForces trimForces(const Heli& heli, const TrimControls& controls) {
    Heli trial = heli;

    trial.input.collectiveOutput = controls[0];
    trial.fmc.forceTrimPosPitch  = controls[1];
    trial.fmc.forceTrimPosRoll   = controls[2];
    trial.fmc.forceTrimPosYaw    = controls[3];
    trial.input.cyclicFwdAft     = 0.0;
    trial.input.cyclicLeftRight  = 0.0;
    trial.input.pedalLeftRight   = 0.0;
    //The mixing at this collective, as fmc sums it
    const ControlMixing mix = fmcControlMixing(trial, std::clamp(controls[0] + trial.fmc.fmcAltHoldCollOut, 0.0, 1.0));
    trial.fmc.mixPitchOut = mix[0];
    trial.fmc.mixRollOut  = mix[1];
    trial.fmc.mixYawOut   = mix[2];
    trial.fmc.mixCollOut  = mix[3];    inputToRotors(trial, false);

    trial.force                     = Vec3{};
    trial.moment                    = Vec3{};
    trial.rigidBody.rigidBodyForce  = Vec3{};
    trial.rigidBody.rigidBodyMoment = Vec3{};
    trial.trim.trimSolving          = true;
    coreUpdateFlightModel(trial);

    std::vector<double> rotorTq;
    double demand = 0.0;
    for (const SimpleRotorRuntime& runtime : trial.simpleRotorRuntime) {
        rotorTq.push_back(runtime.reqEngTorqueInstant);
        demand += runtime.reqEngTorqueInstant;
    }
    double refTq = 0.0;
    for (std::size_t e = 0; e < trial.engines.size(); ++e) {
        demand += trial.engines[e].refTq * trial.drivetrainDrag;
        if (!trial.engineRuntime[e].engFailed) refTq += trial.engines[e].refTq;
    }

    return {trial.force + trial.rigidBody.rigidBodyForce, trial.moment + trial.rigidBody.rigidBodyMoment,
        (refTq > 0.0) ? demand / refTq : 0.0, rotorTq, trial.stabilatorPosition};
}

}
