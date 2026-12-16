/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_mathGetArea

Description:
    Returns the area of a flat four point polygon of any shape: half the cross
    product of its diagonals.

Parameters:
    _A, _B, _C, _D - the corners, in order around the edge

Returns:
    The area [Number]

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_A","_B","_C","_D"];

0.5 * (vectorMagnitude ((_C vectorDiff _A) vectorCrossProduct (_D vectorDiff _B)))
