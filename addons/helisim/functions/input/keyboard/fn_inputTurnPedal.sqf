/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputTurnPedal

Description:
    The pedal that holds a turn: where the yaw moment is zero with the aircraft
    turning at the rate given, the SAS off, at the present weight, air, speed,
    collective and cyclic. Found by running the flight model at a few pedals
    (bmkhs_fnc_trimForces), which leaves the aircraft as it was.

Parameters:
    _heli - The helicopter [Object]
    _rate - Rate of yaw, deg/s, + right [Number]

Returns:
    The pedal, -1..1 + right: the stop, where no pedal holds that rate [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_rate"];

private _kept = ["bmkhs_angVelModelSpace", "bmkhs_fmcSasYawOut", "bmkhs_stabilatorPosition"] apply { [_x, _heli getVariable _x] };
_heli setVariable ["bmkhs_angVelModelSpace", [0.0, 0.0, rad _rate]];
_heli setVariable ["bmkhs_fmcSasYawOut",     0.0];

private _coll  = _heli getVariable "bmkhs_collectiveOutput";
private _pitch = [_heli getVariable "bmkhs_cyclicFwdAft",    _heli getVariable "bmkhs_forceTrimPosPitch"] call bmkhs_fnc_inputFromTrim;
private _roll  = [_heli getVariable "bmkhs_cyclicLeftRight", _heli getVariable "bmkhs_forceTrimPosRoll"]  call bmkhs_fnc_inputFromTrim;
//The yaw moment with the pedal at _this
private _moment = { (([_heli, [_coll, _pitch, _roll, _this]] call bmkhs_fnc_trimForces) select 1) select 2 };

private _low     = -1.0;
private _high    = 1.0;
private _atLow   = _low call _moment;
private _atHigh  = _high call _moment;
private _pedal   = [-1.0, 1.0] select (_rate > 0.0);
if (_atLow * _atHigh < 0.0) then {
    //False position, the end that stays halved so both close in
    private _side = 0;
    for "_i" from 1 to 8 do {
        private _next = ((_low * _atHigh) - (_high * _atLow)) / (_atHigh - _atLow);
        private _step = abs (_next - _pedal);
        _pedal = _next;
        if (_i > 1 && {_step < 0.005}) exitWith {};
        private _at = _pedal call _moment;
        if (_at * _atHigh > 0.0) then {
            _high = _pedal; _atHigh = _at;
            if (_side == 1) then { _atLow = _atLow * 0.5 };
            _side = 1;
        } else {
            _low = _pedal; _atLow = _at;
            if (_side == -1) then { _atHigh = _atHigh * 0.5 };
            _side = -1;
        };
    };
};

{ _heli setVariable _x } forEach _kept;

_pedal
