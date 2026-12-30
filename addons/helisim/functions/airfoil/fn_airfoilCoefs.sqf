/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_airfoilCoefs

Description:
    A section's lift and drag coefficients at an angle of attack and a Mach.

    A section by Mach has mach[], and its rows are {AoA, a CL for each Mach, a
    CD for each Mach}: read between the two columns either side, the end ones
    held past them. A low speed section has no mach[] and gives its {AoA, CL,
    CD} at any.

Parameters:
    _airfoilTable - The section's table[] [Array]
    _machs        - Its mach[], [] for a low speed section [Array]
    _aoa          - deg [Number]
    _mach         - [Number]

Returns:
    [CL, CD, how fast each changes with the angle, a deg, the two rows' angles it is between] - between them a move of the
    angle needs no second read

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_airfoilTable", "_machs", "_aoa", "_mach"];

private _slopes = [];
private _row    = [_airfoilTable, _aoa, _slopes] call bmkhs_fnc_mathLinearInterp;
private _rows   = [_slopes deleteAt 0, _slopes deleteAt 0];
private _count  = count _machs;
if (_count < 2) exitWith { (_row select [1, 2]) + (_slopes select [0, 2]) + _rows };

//{Mach, CL, CD, their slopes} at this angle, read at the blade's Mach
private _byMach = [];
{ _byMach pushBack [_x, _row select (1 + _forEachIndex), _row select (1 + _count + _forEachIndex), _slopes select _forEachIndex, _slopes select (_count + _forEachIndex)] } forEach _machs;

(([_byMach, _mach] call bmkhs_fnc_mathLinearInterp) select [1, 4]) + _rows
