/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputWrite

Description:
    Turns the player's input (bmkhs_input*) into the control positions and what the rotors get.

Parameters:
    _heli    - The helicopter to get information from [Unit].
    _piloted - This player is flying the aircraft [Bool].

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_piloted"];
#include "\bmkhs_helisim\functions\core\core.hpp"

/////////////////////////////////////////////////////////////////////////////////////////////
// Hydraulics           /////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//Hydraulic boost is mechanical control, it never freezes. Unsupplied, everything else does.
private _boost      = _heli getVariable "bmkhs_hydBoost";
private _frozen     = !_boost && {!(_heli getVariable ["bmkhs_fltCtrlsSupplied", true])};
//The tail rotor, lost by having no hydraulic authority to move it or no drive turning it
private _tailFrozen = _frozen
    || {!_boost && {!(_heli getVariable ["bmkhs_tailRtrSupplied", true])}}
    || {!(_heli getVariable ["bmkhs_tailRtrDriven", true])};

//The rate command, per axis: the mouse's, and the keyboard's unless sticky has it
private _ratePitch  = _piloted && {!_frozen} && {bmkhs_pitchScheme == "mouse" || {bmkhs_pitchScheme == "kb" && {!bmkhs_keyboardStickyPitch}}};
private _rateRoll   = _piloted && {!_frozen} && {bmkhs_rollScheme  == "mouse" || {bmkhs_rollScheme  == "kb" && {!bmkhs_keyboardStickyRoll}}};
if (!_ratePitch) then { _heli setVariable ["bmkhs_rateCommandPitchOn", false]; _heli setVariable ["bmkhs_rateCommandPitchRest", false] };
if (!_rateRoll)  then { _heli setVariable ["bmkhs_rateCommandRollOn",  false]; _heli setVariable ["bmkhs_rateCommandRollRest",  false] };

//The proportional collective, taken up afresh when the player has the controls again
private _propColl = _piloted && {!_frozen} && {bmkhs_proportionalCollective} && {bmkhs_keyboardCollective};
if (!_propColl) then { _heli setVariable ["bmkhs_propCollState", "off"] };

//Frozen controls stay where they were
if (_frozen) exitWith {};

//Auto pedal is the feet of a player without pedals - HOTAS pedals in use, it is ignored
private _autoPedal = bmkhs_autoPedal && {bmkhs_pedalScheme != "hotas"};

if (_piloted) then {
    private _deltaTime         = _heli getVariable "bmkhs_deltaTime";
    private _inputLagValue     = getNumber (configOf _heli >> "BMKHS_HeliSim" >> "inputLagValue");
    private _fltControlLockout = _heli getVariable "bmkhs_flightControlLockOut";

    private _cyclicFwdAft      = _heli getVariable "bmkhs_inputPitch";
    private _cyclicLeftRight   = _heli getVariable "bmkhs_inputRoll";
    private _pedalLeftRight    = _heli getVariable "bmkhs_inputPedal";

    //Climbing out of a rolling takeoff, a key held from the wheels blends into its rate by AUTOTAXI_BLEND_FT: its share of the rate
    private _radAltFt   = ((_heli getVariable "bmkhs_radAlt") * METERS_TO_FEET) max 0.0;
    private _climbShare = ((_radAltFt / AUTOTAXI_BLEND_FT) ^ 2) min 1.0;

    /////////////////////////////////////////////////////////////////////////////////////////////
    // Auto Pedal          /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    if (_autoPedal) then {
        _pedalLeftRight = [_heli, _deltaTime, _pedalLeftRight, _climbShare] call bmkhs_fnc_inputAutoPedal;
    };
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Auto Taxi           /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    private _onGround = [_heli] call bmkhs_fnc_stateOnGround;
    private _hasWheels = (_heli getVariable "bmkhs_numWheels") > 0;
    private _autoTaxi = _ratePitch && {bmkhs_autoTaxi} && {_hasWheels};
    private _regime   = _heli getVariable "bmkhs_autoTaxiRegime";
    //Leaving the wheels with the forward key or mouse held is a rolling takeoff. Up to AUTOTAXI_BLEND_FT the key blends into the rate command.
    private _climb    = _autoTaxi && {!_onGround} && {_radAltFt < AUTOTAXI_BLEND_FT}
        && {_regime == "climb" || {_regime == "takeoff" && {_cyclicFwdAft >= RATECMD_DEADBAND}}};
    //On the wheels the pitch key or mouse is a taxi speed. Any other held from the wheels keeps it until released.
    private _taxi     = _autoTaxi && {!_climb} && {_onGround || {abs _cyclicFwdAft >= RATECMD_DEADBAND && {_regime in ["taxi", "takeoff"]}}};
    if (_taxi) then {
        _cyclicFwdAft = [_heli, _deltaTime, _cyclicFwdAft] call bmkhs_fnc_inputAutoTaxi;
        //The rate command takes the axis afresh at lift-off, or with the takeoff hold's loop. Trim is neutral on the ground, as it leaves it.
        _ratePitch = false;
        _heli setVariable ["bmkhs_rateCommandPitchOn",   false];
        _heli setVariable ["bmkhs_rateCommandPitchHeld", 0.0];
        if (_onGround && {_heli getVariable "bmkhs_fmcTrimOn"}) then {
            _heli setVariable ["bmkhs_forceTrimPosPitch", [_heli getVariable "bmkhs_forceTrimPosPitch", 0.0, _deltaTime, RATECMD_TRIM_TIME] call bmkhs_fnc_utilSmooth];
        };
    } else {
        //Lifting off from the forward key's takeoff hold, the rate command takes its loop as it stands - the cyclic carries on
        if (_climb && _regime == "takeoff") then { _heli setVariable ["bmkhs_rateCommandPitchOn", true] };
        _heli setVariable ["bmkhs_autoTaxiRegime", ["off", "climb"] select _climb];
    };
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Rate Command and the FMC ////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //The FMC has an axis: force trim on, and the attitude hold or a director mode on it
    private _fmcPitch = (_heli getVariable "bmkhs_fmcAttHoldAvail")
        && {(_heli getVariable "bmkhs_attHoldActive")
            || {!_onGround && {(((_heli getVariable "bmkhs_fmc") getOrDefault ["AttitudeHold", createHashMap]) getOrDefault ["alwaysOn", 0]) == 1}}};
    private _fmcRoll  = _fmcPitch;
    _fmcPitch = (_heli getVariable "bmkhs_trimOn") && {_heli getVariable "bmkhs_fmcPitchOn"}
        && {_fmcPitch || {(["ias", "hvr"] findIf {_heli getVariable ["bmkhs_fd_" + _x, false]}) >= 0}};
    _fmcRoll  = (_heli getVariable "bmkhs_trimOn") && {_heli getVariable "bmkhs_fmcRollOn"}
        && {_fmcRoll  || {(["hdg", "nav", "hvr"] findIf {_heli getVariable ["bmkhs_fd_" + _x, false]}) >= 0}};
    //Cyclic in use holds force trim; released and settled, it lets go
    private _cyclicInUse = (_ratePitch && {abs _cyclicFwdAft >= RATECMD_DEADBAND}) || {_rateRoll && {abs _cyclicLeftRight >= RATECMD_DEADBAND}};
    if ((_ratePitch || _rateRoll) && {_fmcPitch || _fmcRoll}) then {
        if (_cyclicInUse) then {
            if !(_heli getVariable "bmkhs_forceTrimInterupted") then { [_heli] call bmkhs_fnc_trimForceHold };
        } else {
            if ((_heli getVariable "bmkhs_forceTrimInterupted")
                && {!_ratePitch || {(_heli getVariable "bmkhs_rateCommandPitchSettled") > RATECMD_TRIM_TIME}}
                && {!_rateRoll  || {(_heli getVariable "bmkhs_rateCommandRollSettled")  > RATECMD_TRIM_TIME}}) then {
                [_heli] call bmkhs_fnc_trimForceRelease;
            };
        };
    };
    _heli setVariable ["bmkhs_rateCommandPitchRest", _ratePitch && {_fmcPitch} && {!_cyclicInUse} && {!(_heli getVariable "bmkhs_forceTrimInterupted")}];
    _heli setVariable ["bmkhs_rateCommandRollRest",  _rateRoll  && {_fmcRoll}  && {!_cyclicInUse} && {!(_heli getVariable "bmkhs_forceTrimInterupted")}];
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Rate Command        /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    if (_ratePitch || _rateRoll) then {
        (_heli call BIS_fnc_getPitchBank) params ["_pitch", "_bank"];
        //Body rates: + nose down, + roll left - the cyclic's own sense
        (_heli getVariable "bmkhs_angVelModelSpace") params ["_pitchRate", "_rollRate"];
        //Climbing out, the forward key's share of its rate grows with height; the rest holds the auto taxi pitch floor
        private _share     = [1.0, _climbShare] select (_climb && {_cyclicFwdAft >= RATECMD_DEADBAND});
        private _floorHold = RATECMD_HOLD_GAIN * ([_pitch - (_heli getVariable "bmkhs_autoTaxiPitchFloor")] call CBA_fnc_simplifyAngle180);
        //Resting: cyclic on its trim, the attitude held follows the aircraft
        if (_ratePitch) then {
            if (_heli getVariable "bmkhs_rateCommandPitchRest") then {
                _cyclicFwdAft = 0.0;
                _heli setVariable ["bmkhs_rateCommandPitchRef",  _pitch];
                _heli setVariable ["bmkhs_rateCommandPitchRate", 0.0];
                [_heli getVariable "bmkhs_pid_rateCommandPitch"] call bmkhs_fnc_pidReset;
            } else {
                _cyclicFwdAft = [_heli, _deltaTime, "Pitch", _cyclicFwdAft, bmkhs_pitchScheme == "kb", deg _pitchRate, _pitch, _onGround, _share, _floorHold] call bmkhs_fnc_inputRateCommand;
            };
        };
        if (_rateRoll) then {
            if (_heli getVariable "bmkhs_rateCommandRollRest") then {
                _cyclicLeftRight = 0.0;
                _heli setVariable ["bmkhs_rateCommandRollRef",  _bank];
                _heli setVariable ["bmkhs_rateCommandRollRate", 0.0];
                [_heli getVariable "bmkhs_pid_rateCommandRoll"] call bmkhs_fnc_pidReset;
            } else {
                _cyclicLeftRight = [_heli, _deltaTime, "Roll", _cyclicLeftRight, bmkhs_rollScheme == "kb", deg _rollRate, _bank, _onGround] call bmkhs_fnc_inputRateCommand;
            };
        };
    };
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Flight Ctrl Lockout  /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    if (_fltControlLockout) then {
        //The lockout is for the pilot's own controls - the feet are not locked out
        private _pedalOwn = [_pedalLeftRight, 0.0] select _autoPedal;
        if (
            (_cyclicFwdAft    < CENTER_TRIM_VAL && _cyclicFwdAft    > -CENTER_TRIM_VAL) &&
            (_cyclicLeftRight < CENTER_TRIM_VAL && _cyclicLeftRight > -CENTER_TRIM_VAL) &&
            (_pedalOwn        < CENTER_TRIM_VAL && _pedalOwn        > -CENTER_TRIM_VAL)
           ) then {
                _heli setVariable ["bmkhs_flightControlLockOut", false];
           };
           if (bmkhs_cyclicCenterTrimMode) then {
                _cyclicFwdAft    = 0.0;
                _cyclicLeftRight = 0.0;
           };

           if (bmkhs_pedalCenterTrimMode && {!_autoPedal}) then {
                _pedalLeftRight  = 0.0;
           };
    };
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Auto Taxi Roll       /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //Rolling on the wheels with the roll key or mouse at rest, the hand holds the roll rate at zero:
    //cyclic into a turn as the aircraft leans out of it, and back off as it stands up
    private _pidTaxiRoll = _heli getVariable "bmkhs_pid_autoTaxiRoll";
    private _taxiRoll    = _heli getVariable "bmkhs_autoTaxiRollOut";
    if (_rateRoll && {bmkhs_autoTaxi} && {_onGround} && {_hasWheels}
        && {abs (_heli getVariable "bmkhs_inputRoll") < RATECMD_DEADBAND}
        && {(_heli getVariable "bmkhs_gndSpeed") >= AUTOPEDAL_TAXI_SPD}) then {
        //Roll rate + left, the cyclic's own sense
        _taxiRoll = [_pidTaxiRoll, _deltaTime, 0.0, deg ((_heli getVariable "bmkhs_angVelModelSpace") select 1)] call bmkhs_fnc_pidRun;
    } else {
        [_pidTaxiRoll] call bmkhs_fnc_pidReset;
        _taxiRoll = [_taxiRoll, 0.0, _deltaTime, AUTOTAXI_HAND_TIME] call bmkhs_fnc_utilSmooth;
    };
    _heli setVariable ["bmkhs_autoTaxiRollOut", _taxiRoll];
    _cyclicLeftRight = [_cyclicLeftRight + _taxiRoll, -1.0, 1.0] call BIS_fnc_clamp;
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Cyclic and Pedals    /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    _cyclicFwdAft    = [_heli, "pitch", _cyclicFwdAft,    _inputLagValue] call bmkhs_fnc_actuator;
    _cyclicLeftRight = [_heli, "roll",  _cyclicLeftRight, _inputLagValue] call bmkhs_fnc_actuator;
    _pedalLeftRight  = [_heli, "yaw",   _pedalLeftRight,  _inputLagValue] call bmkhs_fnc_actuator;
    //systemChat format ["_cyclicFwdAft = %1 -- _cyclicLeftRight = %2 -- _pedalLeftRight = %3", _cyclicFwdAft, _cyclicLeftRight, _pedalLeftRight];

    _heli setVariable ["bmkhs_cyclicFwdAft",    _cyclicFwdAft];
    _heli setVariable ["bmkhs_cyclicLeftRight", _cyclicLeftRight];
    if (!_tailFrozen) then {
        _heli setVariable ["bmkhs_pedalLeftRight", _pedalLeftRight];
    };
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Collective           /////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    private _collectiveValue = _heli getVariable "bmkhs_collectiveOutput";
    private _collectiveIn    = _heli getVariable "bmkhs_inputCollective";
    //A flight director vertical mode drives the lever itself (fn_fmc). Moving the collective takes
    //it back and uncouples the mode - an axis has to meet the lever first, so nothing jumps.
    private _fdModes = ((_heli getVariable "bmkhs_fmc") getOrDefault ["FlightDirector", createHashMap]) getOrDefault ["modes", []];
    private _fdColl  = ["ralt", "alt", "altp"] select {(_x in _fdModes) && {_heli getVariable ["bmkhs_fd_" + _x, false]}};
    //However the mode let go
    if (_fdColl isNotEqualTo []) then { _heli setVariable ["bmkhs_collectivePickup", true] };
    if ((_heli getVariable ["bmkhs_collectivePickup", false])
        && {_heli getVariable "bmkhs_inputCollectiveMoved"}
        && {bmkhs_keyboardCollective || {abs (_collectiveIn - _collectiveValue) < 0.03}}) then {
        { [_heli, _x] call bmkhs_fnc_fmcFdMode } forEach _fdColl;
        _heli setVariable ["bmkhs_collectivePickup", false];
    };
    if (_heli getVariable ["bmkhs_collectivePickup", false]) then {
        _heli setVariable ["bmkhs_propCollState", "off"];
    } else {
        _collectiveValue = if (_propColl) then { [_heli, _deltaTime] call bmkhs_fnc_inputProportionalCollective } else { _collectiveIn };
    };
    _collectiveValue = [_heli, "collective", _collectiveValue, _inputLagValue] call bmkhs_fnc_actuator;
    _heli setVariable ["bmkhs_collectiveOutput", _collectiveValue];
};

/////////////////////////////////////////////////////////////////////////////////////////////
// To the rotors        /////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//While the feet are not flying, the foot follows the pedal - they take it from where it is
if (!_piloted || !_autoPedal) then {
    _heli setVariable ["bmkhs_autoPedalPos", [_heli getVariable "bmkhs_pedalLeftRight", _heli getVariable "bmkhs_forceTrimPosYaw"] call bmkhs_fnc_inputGetInterp];
};
//Pilot and trim, SAS, the holds and mixing - each reaches its trim ± 1
private _ftPitch = _heli getVariable "bmkhs_forceTrimPosPitch";
private _ftRoll  = _heli getVariable "bmkhs_forceTrimPosRoll";
private _ftYaw   = _heli getVariable "bmkhs_forceTrimPosYaw";
private _pitch = ([_heli getVariable "bmkhs_cyclicFwdAft", _ftPitch] call bmkhs_fnc_inputGetInterp)
    + (_heli getVariable "bmkhs_fmcSasPitchOut") + (_heli getVariable "bmkhs_fmcAttHoldCycPitchOut") + (_heli getVariable "bmkhs_mixPitchOut");
private _roll  = ([_heli getVariable "bmkhs_cyclicLeftRight", _ftRoll] call bmkhs_fnc_inputGetInterp)
    + (_heli getVariable "bmkhs_fmcSasRollOut") + (_heli getVariable "bmkhs_fmcAttHoldCycRollOut") + (_heli getVariable "bmkhs_mixRollOut");
private _yaw   = ([_heli getVariable "bmkhs_pedalLeftRight", _ftYaw] call bmkhs_fnc_inputGetInterp)
    + (_heli getVariable "bmkhs_fmcSasYawOut") + (_heli getVariable "bmkhs_fmcHdgHoldPedalYawOut") + (_heli getVariable "bmkhs_mixYawOut");
private _coll  = (_heli getVariable "bmkhs_collectiveOutput") + (_heli getVariable "bmkhs_fmcAltHoldCollOut") + (_heli getVariable "bmkhs_mixCollOut");

_heli setVariable ["bmkhs_fltCtrlPitchOut", [_pitch, _ftPitch - 1.0, _ftPitch + 1.0] call BIS_fnc_clamp];
_heli setVariable ["bmkhs_fltCtrlRollOut",  [_roll,  _ftRoll  - 1.0, _ftRoll  + 1.0] call BIS_fnc_clamp];
_heli setVariable ["bmkhs_fltCtrlCollOut",  _coll];
if (!_tailFrozen) then {
    _heli setVariable ["bmkhs_fltCtrlYawOut", [_yaw, _ftYaw - 1.0, _ftYaw + 1.0] call BIS_fnc_clamp];
};
