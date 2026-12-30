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
    [CL, CD]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_airfoilTable", "_machs", "_aoa", "_mach"];

private _row   = [_airfoilTable, _aoa] call bmkhs_fnc_mathLinearInterp;
private _count = count _machs;
if (_count < 2) exitWith { _row select [1, 2] };

//{Mach, CL, CD} at this angle, read at the blade's Mach
private _byMach = [];
{ _byMach pushBack [_x, _row select (1 + _forEachIndex), _row select (1 + _count + _forEachIndex)] } forEach _machs;

([_byMach, _mach] call bmkhs_fnc_mathLinearInterp) select [1, 2]
