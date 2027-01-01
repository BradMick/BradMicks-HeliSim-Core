/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_engine

Description:
    Sourced from JSBSim.

Parameters:
    ...

Returns:
    Lag coeffient required for actuator simulation.

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_inputAxis", "_input", "_lagVal"];
#include "\bmkhs_helisim\functions\systems\systems.hpp"

//The pack's own lag, s. It is the stick's place that lags, trim and all, so a new trim never jumps it. The pedals' is put on in
//fn_inputWrite, on where they end up. The collective has none: a key moves it from where it already is, and a lag would eat the key
if (_heli getVariable ["bmkhs_mechanicalControls", false]) exitWith {
    private _lag = _heli getVariable "bmkhs_mechanicalLagCyclic";
    if (_lag <= 0.0 || {!(_inputAxis in ["pitch", "roll"])}) then { _input } else {
        private _trim = _heli getVariable (["bmkhs_forceTrimPosPitch", "bmkhs_forceTrimPosRoll"] select (_inputAxis == "roll"));
        ([_heli, _inputAxis, _trim + _input, 1.0 / _lag] call bmkhs_fnc_actuatorLag) - _trim
    }
};

//SAS SERVO = a FAST ELECTRICAL path. When SCAS is available (the aircraft's declared SAS with
//its gate[] holding, AND that axis's FMC channel on), the pilot command reaches the swashplate
//through this electrical servo essentially INSTANTLY ("speed of light" - the real aircraft's lag
//is 100% invisible with SCAS on), and the slow mechanical linkage just follows behind. So: SCAS
//available -> output = input (CRISP, unlagged). Otherwise the fast electrical path is gone and
//the command falls back to the raw MECHANICAL LAG (push/pull tubes, bell cranks). An aircraft
//with no SAS declared always flies the mechanical path. (The SCAS rate augmentation itself is
//summed on top downstream in fn_rotorControl; this function is the pilot-command path only.)
private _sasOk = _heli getVariable ["bmkhs_fmcSasAvail", false];
private _scasAvail = switch (_inputAxis) do {
    case "pitch"      : { _sasOk && (_heli getVariable "bmkhs_fmcPitchOn") };
    case "roll"       : { _sasOk && (_heli getVariable "bmkhs_fmcRollOn")  };
    case "yaw"        : { _sasOk && (_heli getVariable "bmkhs_fmcYawOn")   };
    case "collective" : { _sasOk && (_heli getVariable "bmkhs_fmcCollOn")  };
    default { false };
};

//Hydraulic boost - declared, switched on and its gate holding - is crisp on every axis.
private _boostOn = (_heli getVariable ["bmkhs_hydBoost", false])
    && {_heli getVariable ["bmkhs_hydBoostOn", true]}
    && {((_heli getVariable ["bmkhs_hydBoostGate", []]) findIf {
        !(if (_x isEqualType []) then {
            ([_heli, _x select 0] call bmkhs_fnc_systemCircuit) >= (_x select 1)
        } else {
            _heli getVariable [_x, false]
        })
    }) < 0};

if (_scasAvail || _boostOn) then {
    _input   // fast electrical path -> instant, no lag
} else {
    [_heli, _inputAxis, _input, _lagVal] call bmkhs_fnc_actuatorLag   // mechanical lag
};
