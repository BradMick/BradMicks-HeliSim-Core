/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputCyclic

Description:
    The cyclic on one axis: its trim and the stick off it, added. The same
    stick is the same travel from any trim, and a trim set where the stick is
    moves nothing. The pedals' is bmkhs_fnc_inputFromTrim.

Parameters:
    _input - The stick, from its trim, -1 to 1 [Number]
    _trim  - The trim, -1 to 1 [Number]

Returns:
    The control, -1 to 1 [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_input", "_trim"];

((_trim + ((_input max -1.0) min 1.0)) max -1.0) min 1.0
