/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputRateCommand

Description:
    Keyboard or mouse cyclic on one axis, or the pedal while auto pedal has it held. The control
    commands a rate and releasing it holds the attitude. The control is driven from the error
    between the commanded and the measured rate.

Parameters:
    _heli      - The helicopter [Object].
    _deltaTime - Frame time [Number].
    _axis      - "Pitch", "Roll" or "Yaw" [String].
    _key       - The key or mouse, in the control's sense: + forward, + left, + right pedal, -1..1 [Number].
    _isKeyboard - The control is a key: the cyclic's rate builds up, a short press of the pedal is a tap at the tap rate [Bool].
    _measured  - Measured rate in the control's sense: + nose down, + roll left, + yaw right, deg/s [Number].
    _attitude  - Pitch (+ nose up), bank (+ right) or minus the heading, deg [Number].
    _onGround  - Weight on the ground [Bool].
    _share     - Share of its rate the key asks for; the rest asks _rest. 0 on the wheels, under 1 climbing out of a rolling takeoff [Number].
    _rest      - The rate the rest of the key asks for, in the control's sense, deg/s [Number].
    _ease      - The pedal's: taking the control, the rate asked builds from _start at this, deg/s2; 0 at once. The cyclic's has its own [Number].
    _start     - The rate it builds from, in the control's sense, deg/s [Number].

Returns:
    The control, in its own sense [Number].

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"

params ["_heli", "_deltaTime", "_axis", "_key", "_isKeyboard", "_measured", "_attitude", "_onGround", ["_share", 1.0], ["_rest", 0.0], ["_ease", 0.0], ["_start", 0.0]];

private _pid  = _heli getVariable ("bmkhs_pid_rateCommand" + _axis);
private _ref  = _heli getVariable ("bmkhs_rateCommand" + _axis + "Ref");
private _held = _heli getVariable ("bmkhs_rateCommand" + _axis + "Held");
private _rateTap  = _heli getVariable ("bmkhs_rateCommand" + _axis + "RateTap");
private _rateHold = _heli getVariable ("bmkhs_rateCommand" + _axis + "RateHold");

//A mouse at rest is not exactly zero
if (abs _key < RATECMD_DEADBAND) then { _key = 0.0 };

//Taking the axis, or resting on the ground: hold the attitude the aircraft has
if (!(_heli getVariable ("bmkhs_rateCommand" + _axis + "On")) || {_onGround && {_key == 0}}) then { _ref = _attitude };
//Nothing rotates on the ground for the loop to wind up against - but wheels turn the aircraft in yaw
if (!(_heli getVariable ("bmkhs_rateCommand" + _axis + "On")) || {_onGround && {_axis != "Yaw" || {(_heli getVariable "bmkhs_numWheels") == 0}}}) then { [_pid] call bmkhs_fnc_pidReset };

private _released = _held > 0 && {_key == 0};
_held = [0.0, _held + _deltaTime] select (_key != 0);

//The rate asked for, in the cyclic's sense
private _command = 0.0;
if (_key != 0) then {
    //A pedal key's tap is slow, its hold quick. The mouse's travel is the rate.
    _command = _key * ([_rateHold, _rateTap] select (_axis == "Yaw" && {_isKeyboard} && {_held <= RATECMD_TAP_TIME}));
    //On the wheels, or climbing out of a rolling takeoff, the key is all or partly the ground's
    if (_share < 1.0) then { _command = _share * _command + (1.0 - _share) * _rest };
    //Eased in as the control is taken
    if (_ease > 0.0) then {
        private _from = [_start, _heli getVariable ("bmkhs_rateCommand" + _axis + "Rate")] select (_heli getVariable ("bmkhs_rateCommand" + _axis + "On"));
        _command = _from + ([_command - _from, -_ease * _deltaTime, _ease * _deltaTime] call BIS_fnc_clamp);
    };
    //A cyclic key's builds from nothing, as a hand moves the stick
    if (_axis != "Yaw" && {_isKeyboard}) then {
        private _sense = [1.0, -1.0] select (_command < 0.0);
        private _was   = ([0.0, _sense * (_heli getVariable ("bmkhs_rateCommand" + _axis + "Rate"))] select (_heli getVariable ("bmkhs_rateCommand" + _axis + "On"))) max 0.0;
        _command = _sense * ((abs _command) min (_was + (_rateHold * _deltaTime / RATECMD_EASE_CYCLIC)));
    };
} else {
    //Hold where the rate asked for would have stopped: a tap is let go before the aircraft has turned. Forward and left both lower the attitude
    if (_released) then { _ref = _attitude - (_heli getVariable ("bmkhs_rateCommand" + _axis + "Rate")) * RATECMD_COAST };
    _command = RATECMD_HOLD_GAIN * ([_attitude - _ref] call CBA_fnc_simplifyAngle180);
    _command = [_command, -_rateHold, _rateHold] call BIS_fnc_clamp;
};

_heli setVariable ["bmkhs_rateCommand" + _axis + "Ref",  _ref];
_heli setVariable ["bmkhs_rateCommand" + _axis + "Held", _held];
_heli setVariable ["bmkhs_rateCommand" + _axis + "Rate", _command];
_heli setVariable ["bmkhs_rateCommand" + _axis + "On",   true];

//Cyclic from the rate error; its derivative is the angular acceleration. On the wheels no integral: nothing
//damps the yaw there, so what it gathers getting up to the rate would carry the turn past it.
private _out = [[_pid, _deltaTime, _command, _measured, !_onGround] call bmkhs_fnc_pidRun, -1.0, 1.0] call BIS_fnc_clamp;

//Trim - where a centred stick rests, so another crew member takes the controls without a jump
private _trimVar = "bmkhs_forceTrimPos" + _axis;
private _settled = _heli getVariable ("bmkhs_rateCommand" + _axis + "Settled");
_settled = [0.0, _settled + _deltaTime] select (_key == 0 && {!_onGround} && {abs _measured < RATECMD_TRIM_RATE} && {abs _command < RATECMD_TRIM_RATE});
if (_heli getVariable "bmkhs_fmcTrimOn") then {
    //Neutral on the ground
    if (_onGround) then {
        private _rest = switch (_axis) do {
            case "Pitch": { (_heli getVariable "bmkhs_cyclicNeutral") select 0 };
            case "Roll":  { (_heli getVariable "bmkhs_cyclicNeutral") select 1 };
            default       { 0.0 };
        };
        _heli setVariable [_trimVar, [_heli getVariable _trimVar, _rest, _deltaTime, RATECMD_TRIM_TIME] call bmkhs_fnc_utilSmooth];
    };
    //Settled with the control released: the stick's position becomes the trim and the stick centres
    if (_settled > RATECMD_TRIM_TIME && {abs _out > RATECMD_DEADBAND}) then {
        _heli setVariable [_trimVar, if (_axis == "Yaw") then { [[_out, _heli getVariable _trimVar] call bmkhs_fnc_inputFromTrim, -1.0, 1.0] call BIS_fnc_clamp } else { [_out, _heli getVariable _trimVar] call bmkhs_fnc_inputCyclic }];
        [_pid] call bmkhs_fnc_pidReset;
        _out     = 0.0;
        _settled = 0.0;
    };
};
_heli setVariable ["bmkhs_rateCommand" + _axis + "Settled", _settled];

_out
