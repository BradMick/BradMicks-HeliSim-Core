/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputCyclicFromTrim

Description:
    The cyclic over its trim, one axis. The trim is the stick's zero: the input
    moves the control from it one for one, a full 1 either way. So off a trim
    that is not centered it goes past 1. The rotors take that; what is saved as
    a trim or drawn is held to -1 to 1 by whoever saves or draws it.

Parameters:
    _input - The input, -1 to 1 [Number]
    _trim  - The trim, -1 to 1 [Number]

Returns:
    The control, the trim + or - 1 at the most [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_input", "_trim"];

_trim + ((_input max -1.0) min 1.0)
