/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_airfoilCoefs

Description:
    A section's lift and drag coefficients at an angle of attack and a Mach.

    A section by Mach is read between the two columns either side, the end ones
    held past them, and no other column is worked out. A low speed section gives
    its {AoA, CL, CD} at any. Only the half of the table the angle is in is
    searched, from no angle out.

Parameters:
    _section - The section, as bmkhs_fnc_airfoilVariables holds it [Array]
    _aoa     - deg [Number]
    _mach    - [Number]

Returns:
    [CL, CD, how fast each changes with the angle, a deg, the two rows' angles it is between] - between them a move of the
    angle needs no second read

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_section", "_aoa", "_mach"];
_section params ["_machs", "_split", "_below", "_above"];

private _columns = [_above, _below] select (_aoa < _split);
private _count   = count _machs;
if (_count < 2) exitWith {
    private _segment = [];
    private _row     = [_columns select 0, _aoa, _segment] call bmkhs_fnc_mathLinearInterp;
    (_row select [1, 2]) + (_segment select [2, 2]) + (_segment select [0, 2])
};

//The column either side of the blade's Mach, the end one alone past it
private _upper = _machs findIf {_x > _mach};
private _use   = if (_upper < 0) then { [_count - 1] } else { [[_upper - 1, _upper], [0]] select (_upper == 0) };

//{Mach, CL, CD, their slopes} at this angle, read at the blade's Mach. The columns share their angles, so either has the rows
private _segment = [];
private _byMach  = _use apply {
    _segment = [];
    private _row = [_columns select _x, _aoa, _segment] call bmkhs_fnc_mathLinearInterp;
    [_machs select _x, _row select 1, _row select 2, _segment select 2, _segment select 3]
};

(([_byMach, _mach] call bmkhs_fnc_mathLinearInterp) select [1, 4]) + (_segment select [0, 2])
