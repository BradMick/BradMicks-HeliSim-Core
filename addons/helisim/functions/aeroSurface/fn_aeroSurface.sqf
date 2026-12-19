//Quads cut into elements {point, area, chord, normal, debug lines, chord length, chord line position} for bmkhs_fnc_aeroSurfaceGroup.
params ["_surface", "_facing", "_numElements", "_chordLinePos"];

//Always at least one element
_numElements = _numElements max 1;

_facing = [[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]]
          select (["right", "left", "forward", "backward", "up", "down"] find _facing);

//Quad coords - fm_generateAeroSurfacePoints.py's order, A-B the leading edge
//  + A-------------+-------------B
//    |             |             |
//    F-------------E-------------G
//    |             |             |
//  - D-------------+-------------C

private _elements = [];

{
    _x params ["_a_surfaceRootLeadingEdge", "_b_surfaceTipLeadingEdge", "_c_surfaceTipTrailingEdge", "_d_surfaceRootTrailingEdge"];

    private _outline = [
         [_a_surfaceRootLeadingEdge,  _b_surfaceTipLeadingEdge,   "red"]
        ,[_b_surfaceTipLeadingEdge,   _c_surfaceTipTrailingEdge,  "white"]
        ,[_c_surfaceTipTrailingEdge,  _d_surfaceRootTrailingEdge, "white"]
        ,[_d_surfaceRootTrailingEdge, _a_surfaceRootLeadingEdge,  "white"]
    ];

    for "_j" from 0 to (_numElements - 1) do {
        private _a = _a_surfaceRootLeadingEdge  vectorAdd ((_b_surfaceTipLeadingEdge  vectorDiff _a_surfaceRootLeadingEdge)  vectorMultiply (_j / _numElements));
        private _b = _a_surfaceRootLeadingEdge  vectorAdd ((_b_surfaceTipLeadingEdge  vectorDiff _a_surfaceRootLeadingEdge)  vectorMultiply ((_j + 1) / _numElements));
        private _c = _d_surfaceRootTrailingEdge vectorAdd ((_c_surfaceTipTrailingEdge vectorDiff _d_surfaceRootTrailingEdge) vectorMultiply ((_j + 1) / _numElements));
        private _d = _d_surfaceRootTrailingEdge vectorAdd ((_c_surfaceTipTrailingEdge vectorDiff _d_surfaceRootTrailingEdge) vectorMultiply (_j / _numElements));

        private _f = _d vectorAdd ((_a vectorDiff _d) vectorMultiply (1.0 - _chordLinePos));
        private _g = _c vectorAdd ((_b vectorDiff _c) vectorMultiply (1.0 - _chordLinePos));
        private _e = _f vectorAdd ((_g vectorDiff _f) vectorMultiply 0.5);

        private _chordVec  = (_a vectorAdd ((_b vectorDiff _a) vectorMultiply 0.5)) vectorDiff (_d vectorAdd ((_c vectorDiff _d) vectorMultiply 0.5));
        private _chordLine = vectorNormalized _chordVec;

        private _up = vectorNormalized ((vectorNormalized (_g vectorDiff _f)) vectorCrossProduct _chordLine);
        if ((_up vectorDotProduct _facing) < 0.0) then {
            _up = _up vectorMultiply -1.0;
        };

        private _lines = [[_b, _c, "white"], [_d, _a, "white"], [_f, _g, "green"]];
        if (_j == 0) then { _lines append _outline; };

        _elements pushBack [_e, [_a, _b, _c, _d] call bmkhs_fnc_mathGetArea, _chordLine, _up, _lines, vectorMagnitude _chordVec, _chordLinePos];
    };
} forEach _surface;

_elements
