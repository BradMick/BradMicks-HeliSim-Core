/* ----------------------------------------------------------------------------
Function: engineSeedRunning

Description:
    An aircraft placed running - a mission's flying start, a sim's hot start -
    starts running, not from rest. Each engine is ON at FLY, its gas generator
    at idle Ng and its power turbine at governed speed, and the drivetrain is at
    governed speed. The governor takes over from the lever's fuel on the frame,
    as it does at FLY, and the engine settles from there. TGT and oil pressure
    are the engine model's.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"

namespace bmkhs {

void engineSeedRunning(Heli& heli) {
    for (std::size_t e = 0; e < heli.engines.size(); ++e) {
        const Engine& engine   = heli.engines[e];
        EngineRuntime& runtime = heli.engineRuntime[e];
        if (runtime.engFailed) continue;

        runtime.engState           = EngState::on;
        runtime.engPowerLeverState = EngPowerLeverState::fly;
        //The lever's control, controlSet, comes with the controls
        //Already at FLY: no light-off to take residual heat from
        runtime.engPrevLever = EngPowerLeverState::fly;
        runtime.engPctNg     = engine.idleNg;
        runtime.engNp        = 1.0;
        runtime.engPctNp     = engine.npFly;
        //The freewheel gripping
        runtime.engClutch        = true;
        runtime.engFreewheelGrip = 1.0;
        //The lever has travelled
        runtime.engLeverSched = engine.fuelFly;
    }

    //The drivetrain at governed speed, on the shaft reference the transmission and Nr read
    if (heli.engines.empty()) return;
    const double governedRpm = heli.engines[0].npFly * heli.engDesignRpm;
    heli.xmsnOutputRpm = governedRpm;
    heli.state.rtrRpm  = governedRpm / heli.engDesignRpm;
}

}
