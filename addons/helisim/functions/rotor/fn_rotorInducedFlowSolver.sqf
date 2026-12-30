/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorInducedFlowSolver

Description:
    One blade's induced velocity, by momentum theory over its share of the disc:
        vi * sqrt (V^2 + (Vc + vi)^2) = T / (2 rho A)
    One Newton step a frame from the last frame's, the lift's own fall with vi
    in the slope, so it needs no iterations and no relaxation.

    The airfoil is read at the angle last frame's inflow leaves. The new inflow
    moves the angle, and the coefficients along their slopes; only past a row of
    the table is it read again.

Parameters:
    _heli, _rotorIndex, _bladeIndex
    _theta        - Blade pitch at 75% radius, deg
    _V_climb      - The disc's speed along the mast, m/s, + up
    _V_fwd        - Its speed in its own plane, m/s
    _bladeVel     - The blade point's own speed along the mast from flapping,
                    the forward speed at its flap angle and the aircraft's
                    turning, m/s, + up. It is no part of the disc's climb
    _v_75         - The air's speed along the blade's travel at 75% radius, m/s
    _k            - Lift for a lift coefficient of 1 over 2 rho A
    _airfoilTable, _airfoilMachs - Its section (bmkhs_fnc_airfoilCoefs)
    _mach         - The blade point's
    _ground       - The share of it the ground leaves (bmkhs_fnc_rotorGroundEffectSolver)

Returns:
    [the induced flow through the disc, m/s, + down; CL and CD at the angle it leaves; their slopes, a deg] [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_rotorIndex", "_bladeIndex", "_theta", "_V_climb", "_V_fwd", "_bladeVel", "_v_75", "_k", "_airfoilTable", "_airfoilMachs", "_mach", "_ground"];

private _vi       = ((_heli getVariable "bmkhs_rotorInducedFlow") select _rotorIndex) select _bladeIndex;
private _s        = _V_climb + (_ground * _vi);
private _w        = (sqrt (_V_fwd^2 + _s^2)) max 1.0;
private _aoa      = _theta - ((_s + _bladeVel) atan2 _v_75);
([_airfoilTable, _airfoilMachs, _aoa, _mach] call bmkhs_fnc_airfoilCoefs) params ["_liftCoef", "_dragCoef", "_liftSlope", "_dragSlope", "_low", "_high"];

//Lift slope, 0.1 per deg
private _slope    = 5.73 / _v_75;
_vi = _vi - ((_vi * _w) - (_k * (_liftCoef + (_slope * _bladeVel)))) / (_w + (_vi * _s * _ground / _w) + (_k * _slope * _ground));
[_heli, "bmkhs_rotorInducedFlow", _rotorIndex, _bladeIndex, _vi] call bmkhs_fnc_utilSetMultiArrayVariable;

private _flow     = _ground * _vi;
private _aoaNew   = _theta - ((_V_climb + _flow + _bladeVel) atan2 _v_75);
if (_aoaNew < _low || {_aoaNew >= _high}) exitWith {
    [_flow] + (([_airfoilTable, _airfoilMachs, _aoaNew, _mach] call bmkhs_fnc_airfoilCoefs) select [0, 4])
};
[_flow, _liftCoef + (_liftSlope * (_aoaNew - _aoa)), _dragCoef + (_dragSlope * (_aoaNew - _aoa)), _liftSlope, _dragSlope]
