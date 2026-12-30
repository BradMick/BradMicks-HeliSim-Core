/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_trimSolve

Description:
    The controls that hold the aircraft as it is - its speed, attitude, weight
    and air: the collective, and the cyclic and pedal trim. The lift along the
    world's vertical meets the weight and the three moments are nil; the
    attitude is the aircraft's own, so the forces along and across it are left
    to the pilot. With a collective given it is held, and only the moments are
    solved. Newton's method from mid collective, each control's effect found by
    moving it a little (python/dev/trim6.py's way). A control that runs out
    stops at its end.

Parameters:
    _heli       - The helicopter [Object]
    _collective - Held at this, 0 to 1; -1, solved [Number, optional]

Returns:
    [the controls - collective, cyclic pitch trim, cyclic roll trim, pedal trim; the torque they take; trimmed;
    each rotor's demand at the engine shaft, Nm] [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", ["_collective", -1]];
#include "\bmkhs_helisim\functions\core\core.hpp"

//The forces are the frame's impulses, so the weight is too
private _weight = (_heli getVariable "bmkhs_gwt") * GRAVITY * (_heli getVariable "bmkhs_deltaTime");
private _up     = _heli vectorWorldToModel [0, 0, 1];

//What is left over - the lift short of the weight, and the three moments - the torque, and the rotors' demand
private _residual = {
    params ["_at"];
    ([_heli, _at, true] call bmkhs_fnc_trimForces) params ["_force", "_moment", "_torque", "_rotorTq"];
    [[(_force vectorDotProduct _up) - _weight] + _moment, _torque, _rotorTq]
};

//The collective held: neither it nor the lift is solved
private _held      = _collective >= 0;
private _first     = [0, 1] select _held;
private _low       = [0.0, -1.0, -1.0, -1.0];
private _high      = [1.0, 1.0, 1.0, 1.0];
private _controls  = [[0.5, _collective] select _held, 0.0, 0.0, 0.0];
private _converged = false;
for "_iteration" from 1 to TRIM_SOLVE_ITERATIONS do {
    private _left = ([_controls] call _residual) select 0;

    //Each control's effect - moved toward the middle at its end
    private _effect = [];
    for "_k" from _first to 3 do { _effect pushBack [] };
    for "_j" from _first to 3 do {
        private _moved = +_controls;
        private _delta = [TRIM_SOLVE_DELTA, 0 - TRIM_SOLVE_DELTA] select (((_controls select _j) + TRIM_SOLVE_DELTA) > (_high select _j));
        _moved set [_j, (_moved select _j) + _delta];
        private _leftMoved = ([_moved] call _residual) select 0;
        for "_k" from _first to 3 do {
            (_effect select (_k - _first)) pushBack (((_leftMoved select _k) - (_left select _k)) / _delta);
        };
    };
    private _wanted = [];
    for "_k" from _first to 3 do { _wanted pushBack (0 - (_left select _k)) };
    private _step = [_effect, _wanted] call bmkhs_fnc_mathSolveLinear;
    if (_step isEqualTo []) exitWith {};

    //Each step held to its largest, and each control to its travel
    private _largest = 0.0;
    for "_j" from _first to 3 do {
        private _move = ((_step select (_j - _first)) max (0 - TRIM_SOLVE_STEP_MAX)) min TRIM_SOLVE_STEP_MAX;
        private _next = (((_controls select _j) + _move) max (_low select _j)) min (_high select _j);
        _largest = _largest max (abs (_next - (_controls select _j)));
        _controls set [_j, _next];
    };
    if (_largest < TRIM_SOLVE_DONE) exitWith { _converged = true };
};

([_controls] call _residual) params ["_left", "_torque", "_rotorTq"];
private _atStop = false;
for "_j" from _first to 3 do {
    _atStop = _atStop || {(_controls select _j) == (_low select _j)} || {(_controls select _j) == (_high select _j)};
};
private _trimmed = _converged && {!_atStop} && {_held || {abs (_left select 0) <= TRIM_SOLVE_LIFT_TOL * _weight}};

[_controls, _torque, _trimmed, _rotorTq]
