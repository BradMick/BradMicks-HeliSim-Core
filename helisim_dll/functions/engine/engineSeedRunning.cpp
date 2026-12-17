/* ----------------------------------------------------------------------------
Function: engineSeedRunning

Description:
    An aircraft placed running - a mission's flying start, a sim's hot start -
    starts running, not from rest. In order, each step on the last one's result:

        engines   ON at FLY, and the drivetrain at governed speed
        controls  in trim, in the air (trimSeedRunning)
        load      each engine settled at the torque that takes (engineSeedLoad)

    The SQF first sits the wheels on the ground, moves the controls that declare
    running and the parking brake, and solves the systems once. Those come with
    the suspension's placing, the controls and the systems - not ported yet.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void engineSeedRunning(Heli& heli) {
    if (heli.engines.empty()) return;

    for (std::size_t e = 0; e < heli.engines.size(); ++e) {
        const Engine& engine   = heli.engines[e];
        EngineRuntime& runtime = heli.engineRuntime[e];
        if (runtime.engFailed) continue;

        runtime.engState           = EngState::on;
        runtime.engPowerLeverState = EngPowerLeverState::fly;
        //The lever's control, controlSet, comes with the controls
        //Already at FLY: no light-off to take residual heat from
        runtime.engPrevLever = EngPowerLeverState::fly;
        //The freewheel gripping
        runtime.engClutch        = true;
        runtime.engFreewheelGrip = 1.0;
        //The lever has travelled
        runtime.engLeverSched = engine.fuelFly;
    }

    //The drivetrain at governed speed, on the shaft reference the transmission and Nr read
    const double governedRpm = heli.engines[0].npFly * heli.engDesignRpm;
    heli.xmsnOutputRpm = governedRpm;
    heli.state.rtrRpm  = governedRpm / heli.engDesignRpm;

    const TrimLoad load = trimSeedRunning(heli);
    engineSeedLoad(heli, load.torque, load.rotorTq);
}

}
