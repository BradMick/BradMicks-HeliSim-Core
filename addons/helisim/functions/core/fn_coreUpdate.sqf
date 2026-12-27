/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_coreUpdate

Description:
    Updates all of the modules core functions.

Parameters:
    _heli - The helicopter to get information from [Unit].

Returns:
    ...

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli"];
#include "\bmkhs_helisim\functions\core\core.hpp"

if (isGamePaused || CBA_missionTime < 0.1) exitWith {
    _heli setVariable ["bmkhs_previousTime",  diag_tickTime];
};

//Not this machine's - its owner solves it. This copy is kept current from what the owner
//publishes, so the crew station shows it and taking the controls carries on from it.
if (!local _heli) exitWith {
    //Its pack set it up on the machine that owns it; this one may never have built the config.
    if !(_heli getVariable ["bmkhs_configured", false]) then { [_heli] call bmkhs_fnc_coreConfig };
    [_heli] call bmkhs_fnc_coreNetReceive;
    [_heli] call bmkhs_fnc_damageEffects;
};

//Core's cost this frame, for the flight log
private _frameStart = diag_tickTime;

//Repair - before the idle gate: a shut-down aircraft is repaired with nobody aboard
[_heli] call bmkhs_fnc_repair;

//Idle gate - no player aboard and nothing left running
if (((crew _heli) findIf {isPlayer _x}) < 0
    //AI pilot - enable with Preston
    //&& {!(alive driver _heli && {!isPlayer driver _heli})}
    && {((_heli getVariable "bmkhs_engState") findIf {_x != "OFF"}) < 0}
    && {(_heli getVariable "bmkhs_rtrRpm") <= 0.01}
    && {!(_heli getVariable "bmkhs_apuOn")}
    && {!(_heli getVariable "bmkhs_battBusOn")}) exitWith {
    //The frame clock keeps running: the wheels need the frame time, and the first frame awake does not see the whole wait
    [_heli] call bmkhs_fnc_stateDeltaTime;
    //The wheels hold a parked aircraft; Core's rigid body has it until they do
    [_heli] call bmkhs_fnc_suspensionUpdate;
    [_heli] call bmkhs_fnc_rigidBodyUpdate;
};

if (isAutoHoverOn _heli) then {
    _heli action ["AutoHoverCancel", _heli];
};

[_heli] call bmkhs_fnc_stateDeltaTime;

//The steps this frame is worked in - one, unless it is long and Core's rigid body moves the aircraft: Arma's physics
//moves it only once a frame, so there is nothing between to work from
private _frameTime = _heli getVariable "bmkhs_deltaTime";
private _steps     = 1;
if ((_heli getVariable "bmkhs_rigidBodyActive") && {!(_heli getVariable "bmkhs_stepStale")}) then {
    _steps = (ceil (_frameTime / CORE_STEP_MAX)) max 1;
};
private _stepTime = _frameTime / _steps;
_heli setVariable ["bmkhs_frameSteps", _steps];
_heli setVariable ["bmkhs_deltaTime",  _frameTime];

//Environment
[_heli] call bmkhs_fnc_environment;

private _controlTime = 0.0;
private _physicsTime = 0.0;
private _stepsDone   = 0;
for "_step" from 0 to (_steps - 1) do {
    _heli setVariable ["bmkhs_stepStart", _step * _stepTime];
    _heli setVariable ["bmkhs_deltaTime", _stepTime];
    //The force rows are the last step's
    if (_step > 0 && {BMKHS_FORCES_DEBUG}) then { _heli setVariable ["bmkhs_dbgForces", []] };

    //State
    [_heli] call bmkhs_fnc_stateVelocities;
    [_heli] call bmkhs_fnc_stateAccelerations;
    [_heli] call bmkhs_fnc_stateAltitude;

    //G-stress fatigue
    [_heli] call bmkhs_fnc_damageGStress;

    //Input
    private _started = diag_tickTime;
    [_heli] call bmkhs_fnc_trimUpdate;
    [_heli] call bmkhs_fnc_fmc;
    [_heli] call bmkhs_fnc_inputUpdate;
    _controlTime = _controlTime + (diag_tickTime - _started);

    //Preston AI Pilot
    [_heli] call bmkhs_fnc_stateAeroValues;

    //Once a frame, for all of it
    if (_step == 0) then {
        _heli setVariable ["bmkhs_deltaTime", _frameTime];
        //Fuel
        [_heli] call bmkhs_fnc_fuelUpdate;
        [_heli] call bmkhs_fnc_fuelMgmtUpdate;

        //Mass and Balance
        [_heli] call bmkhs_fnc_massUpdate;
        _heli setVariable ["bmkhs_deltaTime", _stepTime];
    };

    //Engines
    [_heli] call bmkhs_fnc_engineUpdate;

    //Transmission
    [_heli] call bmkhs_fnc_transmissionUpdate;

    //Nr, from the RPM the transmission just published
    [_heli] call bmkhs_fnc_stateRtrRpm;

    //Damage - stub, see fn_damageApply
    //[_heli] call bmkhs_fnc_damageApply;

    //Systems - once a frame, for all of it
    if (_step == 0) then {
        _heli setVariable ["bmkhs_deltaTime", _frameTime];
        [_heli] call bmkhs_fnc_systemsUpdate;
        _heli setVariable ["bmkhs_deltaTime", _stepTime];
    };

    //Flight Model
    _started = diag_tickTime;
    [_heli] call bmkhs_fnc_coreUpdateFlightModel;

    //Wheels - after the flight model's forces, before the state goes out
    [_heli] call bmkhs_fnc_suspensionUpdate;
    //Core's rigid body - after every force of the step
    [_heli] call bmkhs_fnc_rigidBodyUpdate;
    _physicsTime = _physicsTime + (diag_tickTime - _started);
    _stepsDone   = _step + 1;

    if (_stepsDone < _steps) then {
        //Arma's physics has it now: the rest of the frame is Arma's
        if !(_heli getVariable "bmkhs_rigidBodyActive") exitWith { _steps = _stepsDone };
        //The next step works from the attitude this one wrote. Not given back, frames are one step from here on. The position
        //is not given back until the next frame: Core's rigid body and the wheels go by Core's own.
        if (((vectorDir _heli) vectorDotProduct (_heli getVariable "bmkhs_rigidBodyDir")) < 0.99999) then {
            _heli setVariable ["bmkhs_stepStale", true];
            _steps = _stepsDone;
            diag_log text format ["[BMKHS] FRAME STEPS: the attitude written was not read back - dir %1 of %2. One step a frame from here.",
                vectorDir _heli, _heli getVariable "bmkhs_rigidBodyDir"];
        };
    };
    if (_stepsDone >= _steps) exitWith {};
};
_heli setVariable ["bmkhs_stepStart", 0.0];
[_heli] call bmkhs_fnc_damageEffects;

//The running state, packed, for everyone else - after the flight model, so it is all one frame
if (isMultiplayer && {(_heli getVariable "bmkhs_lastTimePropagated") + 0.1 < CBA_missionTime}) then {
    [_heli] call bmkhs_fnc_coreNetSend;
    _heli setVariable ["bmkhs_lastTimePropagated", CBA_missionTime];
};

//Control visualizer
[_heli] call bmkhs_fnc_ctrlVisUpdate;

//Engine display
[_heli] call bmkhs_fnc_engDisplayUpdate;

//Flight log - to the RPT, for analysis. Before the readout, which clears the force rows.
[_heli] call bmkhs_fnc_debugFlightLog;

//Forces and moments readout. Runs after every contributor has published its row.
[_heli] call bmkhs_fnc_fmDebugUpdate;

//The systems display owns the hint while it is up - both use hintSilent, and this one
//runs last, so it would simply overwrite the other.
if (bmkhs_fmDebug && {!bmkhs_sysDebug} && {vehicle player == _heli}) then {
    hintSilent format [
    "_cyclicFwdAft = %1
    \n_cyclicLeftRight = %2
    \n_pedalYaw = %3
    \n_collectiveOuput = %4
    \n_stabilatorPosition = %5
    \n--------------------
    \n_springlessCyclic = %6
    \n_springlessPedals = %7
    \n_stickyPitch = %8
    \n_stickyRoll = %9
    \n_stickyYaw = %10
    \n_autoPedal = %11
    \n_cyclicCenterTrimMode = %12
    \n_pedalCenterTrimMode = %13
    \n--------------------
    \n_scheme pitch|roll|pedal = %14
    \n_kbStickyInterupt = %15
    \n_forceTrimInterupted = %16
    \n--------------------
    \n_attHoldCycPitchOut = %17
    \n_sasPitchOut = %18
    \n_attHoldCycRollOut = %19
    \n_sasRollOut = %20
    \n_hdgHoldPedalYawOut = %21
    \n_sasYawOut = %22
    \n_altHoldCollOut = %23
    \n--------------------
    \n_forceTrimPosPitch = %24
    \n_forceTrimPosRoll = %25
    \n_forceTrimPosPedal = %26
    \n--------------------
    \n_centerOfMass = [%27, %28, %29]
    \n_grossWeight = %30 lbs
    \n--------------------
    \n_attHoldActive = %31
    \n_attHoldSubMode = %32
    \n--------------------
    \n_altHoldActive = %33
    \n_altHoldSubMode = %34
    \n--------------------
    \n_hdgHoldActive = %35
    \n_hdgHoldSubMode = %36
    \n--------------------
    \n_flightControlLockOut = %37
    \n--------------------
    \nPitch = %38 Roll = %39
    \nYaw = %41  Sideslip = %40
    \n--------------------
    \nPitchActive = %42 APTarget = %43
    \nRollActive = %44  ARTarget = %45
    ",
    _heli getVariable "bmkhs_cyclicFwdAft" toFixed 3,                    //1
    _heli getVariable "bmkhs_cyclicLeftRight" toFixed 3,                 //2
    _heli getVariable "bmkhs_pedalLeftRight" toFixed 3,                  //3
    _heli getVariable "bmkhs_collectiveOutput" toFixed 3,                //4
    _heli getVariable "bmkhs_stabilatorPosition" toFixed 3,                 //5
    bmkhs_springlessCyclic,                                          //6
    bmkhs_springlessPedals,                                          //7
    bmkhs_keyboardStickyPitch,                                       //8
    bmkhs_keyboardStickyRoll,                                        //9
    bmkhs_keyboardGamepadStickyYaw,                                  //10
    bmkhs_autoPedal,                                                 //11
    bmkhs_cyclicCenterTrimMode,                                          //12
    bmkhs_pedalCenterTrimMode,                                           //13
    [bmkhs_pitchScheme, bmkhs_rollScheme, bmkhs_pedalScheme] joinString "|", //14
    _heli getVariable "bmkhs_kbStickyInterupt",                          //15
    _heli getVariable "bmkhs_forceTrimInterupted",                          //16
    _heli getVariable "bmkhs_fmcAttHoldCycPitchOut" toFixed 3,          //17
    _heli getVariable "bmkhs_fmcSasPitchOut" toFixed 3,                 //18
    _heli getVariable "bmkhs_fmcAttHoldCycRollOut" toFixed 3,           //19
    _heli getVariable "bmkhs_fmcSasRollOut" toFixed 3,                  //20
    _heli getVariable "bmkhs_fmcHdgHoldPedalYawOut" toFixed 3,          //21
    _heli getVariable "bmkhs_fmcSasYawOut" toFixed 3,                   //22
    _heli getVariable "bmkhs_fmcAltHoldCollOut" toFixed 3,              //23
    _heli getVariable "bmkhs_forceTrimPosPitch" toFixed 3,                 //24
    _heli getVariable "bmkhs_forceTrimPosRoll" toFixed 3,                  //25
    _heli getVariable "bmkhs_forceTrimPosYaw" toFixed 3,                   //26
    (getCenterOfMass _heli) select 0 toFixed 3,   //27
    (getCenterOfMass _heli) select 1 toFixed 3,   //28
    (getCenterOfMass _heli) select 2 toFixed 3,   //29
    ((_heli getVariable "bmkhs_gwt") * 2.20462) toFixed 0,              //30
    _heli getVariable "bmkhs_attHoldActive",                               //31
    _heli getVariable "bmkhs_attHoldSubMode",                              //32
    _heli getVariable "bmkhs_altHoldActive",                               //33
    _heli getVariable "bmkhs_altHoldSubMode",                              //34
    _heli getVariable "bmkhs_hdgHoldActive",                               //35
    _heli getVariable "bmkhs_hdgHoldSubMode",                              //36
    _heli getVariable "bmkhs_flightControlLockOut",                     //37
    _heli call BIS_fnc_getPitchBank select 0 toFixed 2,                       //38
    _heli call BIS_fnc_getPitchBank select 1 toFixed 2,                       //39
    _heli getVariable "bmkhs_aero_beta_deg" toFixed 2,                  //40
    ([player getRelDir _heli] call CBA_fnc_simplifyAngle180) toFixed 2,       //41
    _heli getVariable "bmkhs_prestonPitchActive",                          //42
    _heli getVariable "bmkhs_prestonPitchTarget" toFixed 1,                //43
    _heli getVariable "bmkhs_prestonRollActive",                           //44
    _heli getVariable "bmkhs_prestonRollTarget" toFixed 1                  //45
    ];
};

//Added to the flight log's tally, which it starts and reads at each row
private _cost = _heli getVariable ["bmkhs_frameCost", []];
if (_cost isNotEqualTo []) then {
    _cost params ["_frames", "_coreSum", "_controlSum", "_physicsSum", "_sinceTick", "_sinceTime"];
    _heli setVariable ["bmkhs_frameCost", [
        _frames + 1, _coreSum + diag_tickTime - _frameStart, _controlSum + _controlTime, _physicsSum + _physicsTime,
        _sinceTick, _sinceTime
    ]];
};
