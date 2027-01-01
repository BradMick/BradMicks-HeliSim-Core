/* ----------------------------------------------------------------------------
Function: coreCtrlVis

Description:
    What the control indicator shows, as fn_ctrlVisUpdate reads it: the pilot's
    controls about their trim, the trim, and what the SAS and the holds add to it.

Parameters:
    heli   - The caller's number for the aircraft [Number]
    values - Filled: pitch + forward, roll + left, pedal + right, each -1..1;
             collective 0..1 [CoreCtrlVis]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/core/core.h"
#include "functions/input/input.h"

#include <algorithm>

void coreCtrlVis(int heli, CoreCtrlVis* values) {
    using namespace bmkhs;
    if (!values) return;
    const Heli& helicopter = coreHeli(heli);
    const Input& input = helicopter.input;
    const Fmc& fmc = helicopter.fmc;

    //The cyclic is shown from where it is rigged neutral
    const auto& level  = helicopter.cyclicNeutral;
    values->pitch      = inputFromNeutral(inputCyclic(input.cyclicFwdAft, fmc.forceTrimPosPitch), level[0]);
    values->roll       = inputFromNeutral(inputCyclic(input.cyclicLeftRight, fmc.forceTrimPosRoll), level[1]);
    values->pedal      = std::clamp(inputFromTrim(input.pedalLeftRight, fmc.forceTrimPosYaw), -1.0, 1.0);
    values->collective = std::clamp(input.collectiveOutput, 0.0, 1.0);

    values->trimPitch = inputFromNeutral(fmc.forceTrimPosPitch, level[0]);
    values->trimRoll  = inputFromNeutral(fmc.forceTrimPosRoll, level[1]);
    values->trimPedal = std::clamp(fmc.forceTrimPosYaw, -1.0, 1.0);

    values->sasPitch = inputFromNeutral(fmc.fmcSasPitchOut + fmc.fmcAttHoldCycPitchOut + fmc.forceTrimPosPitch, level[0]);
    values->sasRoll  = inputFromNeutral(fmc.fmcSasRollOut + fmc.fmcAttHoldCycRollOut + fmc.forceTrimPosRoll, level[1]);
    values->sasPedal = std::clamp(fmc.fmcHdgHoldPedalYawOut + fmc.forceTrimPosYaw, -1.0, 1.0);
}