/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputFromTrim

Description:
    A control over its trim: pitch, roll or the pedals. The trim is where the
    input starts from, and the input is the share of the travel from there to the stop
    on its side. So from any trim a full input reaches the stop, -1 or 1, and
    no trim takes any of the control away.

Parameters:
    _input - The input, -1 to 1 [Number]
    _trim  - The trim, -1 to 1 [Number]

Returns:
    The control, -1 to 1 [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_input", "_trim"];

private _share = (_input max -1.0) min 1.0;
private _stop  = [1.0, -1.0] select (_share < 0.0);

((_trim + ((_stop - _trim) * abs _share)) max -1.0) min 1.0
