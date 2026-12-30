/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorVariables

Description:
    Loads the blade element rotors helisim_rotor.hpp declares and seeds what
    they carry. Each rotor becomes one hashmap keyed by the config's own
    property names, as the simple rotor's.

Parameters:
    _heli   - The helicopter to get information from [Unit].
    _config - The aircraft's HeliSim config [Config].

Returns:
    ...

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
params ["_heli", "_config"];

//Fields read straight off the rotor's class. The key a reader asks for IS the config property name.
private _numFields  = [
     "numBlades"
   , "mastLength"
   , "gearRatio"
   , "bladeRadius"
   , "bladeChord"
   , "bladeMass"
   , "bladeRootAngle"
   , "bladeTwist"
   , "hingeOffsetRatio"
   , "droopAngle"
   , "delta3"
   , "pitchMin"
   , "pitchMid"
   , "pitchMax"
   , "rollMin"
   , "rollMid"
   , "rollMax"
   , "collMin"
   , "collMid"
   , "collMax"
   , "groundEffect"
];
private _arrFields  = ["pivot", "rotation"];
private _textFields = ["airfoil", "animSource", "hitPoint"];
//{airspeed kt, value} rows - optional, held in m/s
private _ktFields   = ["torqueCorrection", "sideForceCorrection"];
//Without any of them the rotor does nothing - bmkhs_fnc_rotorUpdate
private _required   = ["numBlades", "bladeRootAngle", "hingeOffsetRatio", "droopAngle"];

private _numRotors  = getNumber (_config >> "numRotors");
private _rotors     = [];
private _missing    = [];
for "_i" from 1 to _numRotors do {
    private _r     = (_config >> "Rotors") >> format ["Rotor%1%2", ["0", ""] select (_i > 9), _i];
    private _rotor = createHashMap;

    _rotor set ["type", [MAIN, TAIL] select (toLower getText (_r >> "type") == "tail")];
    _rotor set ["dir",  [CCW,  CW  ] select (toLower getText (_r >> "direction") == "cw")];
    { _rotor set [_x, getNumber (_r >> _x)]; } forEach _numFields;
    { _rotor set [_x, getArray  (_r >> _x)]; } forEach _arrFields;
    { _rotor set [_x, getText   (_r >> _x)]; } forEach _textFields;
    { _rotor set [_x, (getArray (_r >> _x)) apply { [(_x select 0) * KNOTS_TO_MPS, _x select 1] }]; } forEach _ktFields;
    _missing append ((_required select { !isNumber (_r >> _x) }) apply { format ["rotor %1 %2", _i, _x] });

    _rotors pushBack _rotor;
};
_heli setVariable ["bmkhs_numRotors", _numRotors];
_heli setVariable ["bmkhs_rotors",    _rotors];

//RUNTIME STATE - accumulators and filter state the model carries frame to frame.
//Static arrays sized for up to 6 rotors, indexed by rotor index.
// Per-blade accumulated aerodynamic flap moments (N·m), one 4-element array per rotor
_heli setVariable ["bmkhs_rotorFlapMoment", _rotors apply { private _each = []; _each resize [_x get "numBlades", 0.0]; _each }];
// Azimuth (degrees) at which each virtual blade's moment was computed
_heli setVariable ["bmkhs_rotorBladeAzimuth", _rotors apply { private _each = []; _each resize [_x get "numBlades", 0.0]; _each }];
// Induced velocity (m/s), one per blade, carried from frame to frame - the first frame's is a guess to start from
_heli setVariable ["bmkhs_rotorInducedFlow", _rotors apply {
    private _vi = [];
    _vi resize [_x get "numBlades", 5.0];
    _vi
}];
// Accumulated aerodynamic drag torque reaction on fuselage (N·m), one scalar per rotor
_heli setVariable ["bmkhs_rotorReactionTorque", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
// Accumulated rotor thrust (N) per rotor — sum of all element lift across all blades this frame
_heli setVariable ["bmkhs_rotorThrustAccum",    [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
// Coning, deg, and its rate, rad/s, one per rotor. A main rotor starts on its droop stop
_heli setVariable ["bmkhs_rotorCone",     _rotors apply { -(_x get "droopAngle") }];
_heli setVariable ["bmkhs_rotorConeRate", _rotors apply { 0.0 }];
// Disc tilt: {tail up, advancing side up} rad and their rates, rad/s, one set per rotor
_heli setVariable ["bmkhs_rotorFlap", _rotors apply { [0.0, 0.0, 0.0, 0.0] }];

// Blade pitch, deg: {mean, fore and aft cyclic, lateral cyclic}, one set per rotor
_heli setVariable ["bmkhs_rotorFeather", _rotors apply { [0.0, 0.0, 0.0] }];

_heli setVariable ["bmkhs_rotorConfigured", _numRotors > 0 && {_missing isEqualTo []}];
if (bmkhs_rotorModel == 1 && {_numRotors < 1 || {_missing isNotEqualTo []}}) then {
    if (_missing isEqualTo []) then { _missing = ["numRotors"] };
    (format ["[BMKHS] ROTOR CONFIG ERROR: helisim_rotor.hpp is missing %1. The BET rotor does nothing.", _missing joinString ", "]) call bmkhs_fnc_utilConfigError;
};
