//Elements combined into one: their summed area at their area-weighted point, chord and normal, and the set's length
//along that chord, leading edge to trailing edge.
params ["_elements"];

private _area  = 0.0;
private _point = [0.0, 0.0, 0.0];
private _chord = [0.0, 0.0, 0.0];
private _up    = [0.0, 0.0, 0.0];
private _lines = [];

{
    _x params ["_e", "_a", "_chordLine", "_normal", "_l"];

    _area  = _area + _a;
    _point = _point vectorAdd (_e vectorMultiply _a);
    _chord = _chord vectorAdd (_chordLine vectorMultiply _a);
    _up    = _up vectorAdd (_normal vectorMultiply _a);
    _lines append _l;
} forEach _elements;

_up = vectorNormalized _up;

//Chord square to the normal
_chord = vectorNormalized (_chord vectorDiff (_up vectorMultiply (_chord vectorDotProduct _up)));

private _along = [];
{
    _x params ["_e", "", "_chordLine", "", "", "_chordLength", "_chordLinePos"];
    _along pushBack (_chord vectorDotProduct (_e vectorAdd (_chordLine vectorMultiply (_chordLength * _chordLinePos))));
    _along pushBack (_chord vectorDotProduct (_e vectorAdd (_chordLine vectorMultiply (_chordLength * (_chordLinePos - 1.0)))));
} forEach _elements;

[_point vectorMultiply (1.0 / _area), _area, _chord, _up, _lines, (selectMax _along) - (selectMin _along)]
