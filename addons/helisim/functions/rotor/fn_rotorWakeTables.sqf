/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorWakeTables

Description:
    A surface's rotorWake[], what of the main rotor's induced flow reaches it by
    the wake's skew and the disc's tilt aft, deg, cut in two for
    rotorWakeSolver. One table: its header the tilts, each row the skew, the
    share down at each tilt, then the share aft. Optional.

Parameters:
    _surface - The surface's class [Config]

Returns:
    [the shares down, the shares aft], each empty where it declares none [Array]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_surface"];

private _wake  = getArray (_surface >> "rotorWake");
if (_wake isEqualTo []) exitWith { [[], []] };
private _tilts = (count (_wake select 0)) - 1;
[1, 1 + _tilts] apply {
    private _from = _x;
    [_wake apply { [_x select 0] + (_x select [[_from, 1] select ((_x select 0) isEqualType ""), _tilts]) }, "rotorWake"] call bmkhs_fnc_mathBuildInterpGrid
}
