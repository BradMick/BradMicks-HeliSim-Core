/* ----------------------------------------------------------------------------
Function: actuator

Description:
    A control's path to the rotors. With SAS on the axis, or hydraulic boost,
    the command arrives at once; otherwise through the mechanical lag
    (actuatorLag). Sourced from JSBSim.

Parameters:
    heli      - The helicopter [Heli]
    inputAxis - The control's axis [ControlAxis]
    input     - The command [Number]
    lagVal    - The mechanical lag, as the pack's inputLagValue [Number]

Returns:
    The command at the rotors [Number]
---------------------------------------------------------------------------- */
#include "functions/actuator/actuator.h"

#include "functions/core/core.h"
#include "functions/util/util.h"

namespace bmkhs {

double actuator(Heli& heli, ControlAxis inputAxis, double input, double lagVal) {
    //SAS SERVO = a FAST ELECTRICAL path. When SCAS is available (the aircraft's declared SAS with
    //its gate[] holding, AND that axis's FMC channel on), the pilot command reaches the swashplate
    //through this electrical servo essentially INSTANTLY ("speed of light" - the real aircraft's lag
    //is 100% invisible with SCAS on), and the slow mechanical linkage just follows behind. So: SCAS
    //available -> output = input (CRISP, unlagged). Otherwise the fast electrical path is gone and
    //the command falls back to the raw MECHANICAL LAG (push/pull tubes, bell cranks). An aircraft
    //with no SAS declared always flies the mechanical path. (The SCAS rate augmentation itself is
    //summed on top downstream in fn_rotorControl; this function is the pilot-command path only.)
    const Fmc& fmc   = heli.fmc;
    const bool sasOk = fmc.fmcSasAvail;
    bool scasAvail   = false;
    switch (inputAxis) {
        case ControlAxis::pitch:      scasAvail = sasOk && fmc.fmcPitchOn; break;
        case ControlAxis::roll:       scasAvail = sasOk && fmc.fmcRollOn;  break;
        case ControlAxis::yaw:        scasAvail = sasOk && fmc.fmcYawOn;   break;
        case ControlAxis::collective: scasAvail = sasOk && fmc.fmcCollOn;  break;
    }

    //Hydraulic boost - declared, switched on and its gate holding - is crisp on every axis.
    const Actuator& act = heli.actuator;
    const bool boostOn  = act.hydBoost && act.hydBoostOn && utilGateOpen(heli, act.hydBoostGate);

    //Fast electrical path -> instant, no lag; otherwise mechanical lag
    return (scasAvail || boostOn) ? input : actuatorLag(heli, inputAxis, input, lagVal);
}

}
