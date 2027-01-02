/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorInducedFlowSolver

Description:
    One blade element's induced velocity, by momentum theory over its share of the disc:
        vi * sqrt (V^2 + (Vc + vi)^2) = T / (2 rho A)
    One Newton step a frame from the last frame's, the lift's own fall with vi
    in the slope, so it needs no iterations and no relaxation.

    The airfoil is read at the angle last frame's inflow leaves. The new inflow
    moves the angle, and the coefficients along their slopes; only past a row of
    the table is it read again.

Parameters:
    _vi           - Last frame's, m/s
    _theta        - Blade pitch there, deg
    _V_climb      - The disc's speed along the mast, m/s, + up
    _V_fwd        - Its speed in its own plane, m/s
    _bladeVel     - The blade point's own speed along the mast from flapping,
                    the forward speed at its flap angle and the aircraft's
                    turning, m/s, + up. It is no part of the disc's climb
    _v            - The air's speed along the blade's travel there, m/s, - from
                    behind: inboard on the retreating side
    _k            - Lift for a lift coefficient of 1 over 2 rho A
    _section      - Its airfoil section (bmkhs_fnc_airfoilCoefs)
    _mach         - The blade point's
    _ground       - The share of it the ground leaves (bmkhs_fnc_rotorGroundEffectSolver)
    _lag          - How far the section's stall lags its angle, deg: it is read
                    that much behind, and its lift goes on rising from there
                    (bmkhs_fnc_rotorDynamicStallSolver)
    _cosYaw       - The air across the blade over all of it in the blade's plane
                    (bmkhs_fnc_rotorYawedFlowSolver)

Returns:
    [the induced flow through the disc, m/s, + down; CL and CD at the angle it leaves; their slopes, a deg;
    what to start from next frame] [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_vi", "_theta", "_V_climb", "_V_fwd", "_bladeVel", "_v", "_k", "_section", "_mach", "_ground", "_lag", "_cosYaw"];

//What the lift read _lag deg behind is multiplied by: on the line from no lift through it. _from is from no lift
private _carried = {
    params ["_from"];
    if (_lag == 0.0 || {abs (_from - _lag) < 0.1}) then { 1.0 } else { _from / (_from - _lag) }
};

private _s        = _V_climb + (_ground * _vi);
private _w        = (sqrt (_V_fwd^2 + _s^2)) max 1.0;
private _aoa      = _theta - ((_s + _bladeVel) atan2 _v);
//The tables run from -180 to 180 deg
if (_aoa > 180.0) then { _aoa = _aoa - 360.0 } else { if (_aoa < -180.0) then { _aoa = _aoa + 360.0 } };
([_section, _aoa, _lag, _mach, _cosYaw] call bmkhs_fnc_rotorYawedFlowSolver) params ["_liftCoef", "_dragCoef", "_liftSlope", "_dragSlope", "_low", "_high", "_liftAngle", "_liftAngleSlope"];

//With the air from behind, the section's lift is down
private _up       = ([_liftCoef, -_liftCoef] select (_v < 0.0)) * ([_liftAngle] call _carried);
//Lift slope, 0.1 per deg
private _slope    = 5.73 / ((abs _v) max 1.0);
_vi = _vi - ((_vi * _w) - (_k * (_up + (_slope * _bladeVel)))) / (_w + (_vi * _s * _ground / _w) + (_k * _slope * _ground));

private _flow     = _ground * _vi;
private _aoaNew   = _theta - ((_V_climb + _flow + _bladeVel) atan2 _v);
if (_aoaNew > 180.0) then { _aoaNew = _aoaNew - 360.0 } else { if (_aoaNew < -180.0) then { _aoaNew = _aoaNew + 360.0 } };
if (_aoaNew < _low || {_aoaNew >= _high}) then {
    ([_section, _aoaNew, _lag, _mach, _cosYaw] call bmkhs_fnc_rotorYawedFlowSolver) params ["_lift", "_drag", "_liftPer", "_dragPer", "", "", "_angle"];
    _liftAngle = _angle;
    _liftCoef  = _lift;
    _dragCoef  = _drag;
    _liftSlope = _liftPer;
    _dragSlope = _dragPer;
} else {
    _liftCoef = _liftCoef + (_liftSlope * (_aoaNew - _aoa));
    _dragCoef = _dragCoef + (_dragSlope * (_aoaNew - _aoa));
    _liftAngle = _liftAngle + (_liftAngleSlope * (_aoaNew - _aoa));
};
[_flow, _liftCoef * ([_liftAngle] call _carried), _dragCoef, _liftSlope, _dragSlope, _vi]
