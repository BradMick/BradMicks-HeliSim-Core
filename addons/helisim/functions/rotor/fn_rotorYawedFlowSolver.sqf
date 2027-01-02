/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorYawedFlowSolver

Description:
    A section's lift and drag with the air running out along the blade as well as
    across it. Only the air across makes lift, so the section reads a smaller
    angle the more the air is yawed: it stalls later and lifts more at its most,
    and short of the stall the lift does not change.

    NASA CR-166309, pages 5.1-23 to 5.1-28, simple sweep theory. Past the stall
    the angle read runs straight on to 180 deg, as it has it. It goes by the
    blade's own air, so it is every rotor's.

Parameters:
    _section - Its airfoil section (bmkhs_fnc_airfoilCoefs)
    _aoa     - Its angle across the blade, deg
    _lag     - How far its stall lags that, deg (bmkhs_fnc_rotorDynamicStallSolver)
    _mach    - Of the air across
    _cosYaw  - The air across over all of it in the blade's plane

Returns:
    [CL, CD, on the air across; their slopes, a deg; the two angles they hold between; the angle from no lift the lift is read for, deg,
    and how fast it goes with the blade's own] [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_section", "_aoa", "_lag", "_mach", "_cosYaw"];

private _zero    = _section select 4;
private _angle   = _aoa - _zero;
private _squared = _cosYaw * _cosYaw;

//The angle from no lift a section is read at, deg, how fast it goes with its own, and the angles that holds between
private _yawed = {
    params ["_share"];
    private _edge = (YAWED_STALL / _share) min YAWED_EDGE_MAX;
    if (abs _angle <= _edge) exitWith { [_angle * _share, _share, -_edge, _edge] };
    private _slope = (180.0 - (_edge * _share)) / (180.0 - _edge);
    private _read  = (_edge * _share) + (_slope * ((abs _angle) - _edge));
    [[-_read, _slope, -360.0, -_edge], [_read, _slope, _edge, 360.0]] select (_angle > 0.0)
};
([_squared] call _yawed) params ["_liftAngle", "_liftPer", "_liftFrom", "_liftTo"];
([_cosYaw]  call _yawed) params ["_dragAngle", "_dragPer", "_dragFrom", "_dragTo"];

([_section, _liftAngle + _zero - _lag, _mach] call bmkhs_fnc_airfoilCoefs) params ["_lift", "", "_liftSlope", "", "_liftLow", "_liftHigh"];
([_section, _dragAngle + _zero - _lag, _mach] call bmkhs_fnc_airfoilCoefs) params ["", "_drag", "", "_dragSlope", "_dragLow", "_dragHigh"];

//The angles, its own, that both readings hold between
private _toLift = _lag - _zero - _liftAngle;
private _toDrag = _lag - _zero - _dragAngle;
private _low    = selectMax [_aoa + ((_liftLow  + _toLift) / _liftPer), _aoa + ((_dragLow  + _toDrag) / _dragPer), _liftFrom + _zero, _dragFrom + _zero];
private _high   = selectMin [_aoa + ((_liftHigh + _toLift) / _liftPer), _aoa + ((_dragHigh + _toDrag) / _dragPer), _liftTo   + _zero, _dragTo   + _zero];

[_lift / _squared, _drag / _cosYaw, _liftSlope * _liftPer / _squared, _dragSlope * _dragPer / _cosYaw, _low, _high, _liftAngle, _liftPer]
