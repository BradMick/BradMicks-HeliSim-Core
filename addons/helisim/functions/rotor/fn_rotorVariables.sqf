/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rotorVariables

Description:
    Loads the rotors helisim_rotor.hpp declares, and what it says for the whole
    aircraft: the turn rates, the rotor speed limits and the taxi fade. Seeds
    what the rotors carry. Each rotor becomes one hashmap keyed by the config's
    own property names.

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
   , "pitchRate"
   , "rollRate"
   , "yawRate"
];
private _arrFields  = ["pivot", "rotation"];
private _textFields = ["airfoil", "animSource", "hitPoint", "damageRole"];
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
    //Never-exceed speed, kt - optional, 180 when not declared; held in m/s
    _rotor set ["vne", ([180, getNumber (_r >> "vne")] select (isNumber (_r >> "vne"))) * KNOTS_TO_MPS];
    _missing append ((_required select { !isNumber (_r >> _x) }) apply { format ["rotor %1 %2", _i, _x] });

    _rotors pushBack _rotor;
};
_heli setVariable ["bmkhs_numRotors", _numRotors];
_heli setVariable ["bmkhs_rotors",    _rotors];

//The turn rates, deg/s: what a held key or full mouse travel asks
{
    _x params ["_axis", "_field", "_kind"];
    private _of   = _rotors select { (_x get "type") == _kind };
    private _rate = if (_of isEqualTo []) then { 0.0 } else { (_of select 0) get _field };
    if (_rate <= 0.0) then {
        format ["[BMKHS] ROTOR CONFIG ERROR: the %1 rotor's %2 is missing. The keys and mouse do nothing on that axis.", ["main", "tail"] select (_kind == TAIL), _field] call bmkhs_fnc_utilConfigError;
    };
    _heli setVariable ["bmkhs_rateCommand" + _axis + "RateHold", _rate];
    _heli setVariable ["bmkhs_rateCommand" + _axis + "RateTap",  _rate * RATECMD_TAP_SHARE];
} forEach [["Pitch", "pitchRate", MAIN], ["Roll", "rollRate", MAIN], ["Yaw", "yawRate", TAIL]];
//{normal low, normal high, high rotor, maximum}
_heli setVariable ["bmkhs_nrLimits",        getArray (_config >> "nrLimits")];
//Cyclic against collective - {scale at the floor, collective at the floor, collective at full}.
//Empty when not declared, and they do not fade. Wheels declared without it is a config error.
private _cyclicFade = getArray (_config >> "cyclicFade");
if (count _cyclicFade != 3) then {
    if (isClass (_config >> "Wheels")) then {
        "[BMKHS] ROTOR CONFIG ERROR: Wheels declared but cyclicFade[] {scale at floor, collective at floor, collective at full} is missing. Cyclic authority does not fade." call bmkhs_fnc_utilConfigError;
    };
    _cyclicFade = [];
};
_heli setVariable ["bmkhs_cyclicFade",      _cyclicFade];

//What the drivetrain, the gauges and the damage read - seeded because they are read before anything has written them
_heli setVariable ["bmkhs_reqEngTorque",        _rotors apply { 0.0 }];
_heli setVariable ["bmkhs_reqEngTorqueInstant", _rotors apply { 0.0 }];
_heli setVariable ["bmkhs_rtrThrust",           _rotors apply { 0.0 }];
_heli setVariable ["bmkhs_rtrMoi",              _rotors apply { 0.0 }];
_heli setVariable ["bmkhs_rtrAzimuth",          _rotors apply { 0.0 }];
_heli setVariable ["bmkhs_rtrImbalance",        _rotors apply { 0.0 }];
//Per main rotor blade: [failure mode, track error]
_heli setVariable ["bmkhs_bladeState",          _rotors apply {
    private _blades = [];
    if ((_x get "type") == MAIN) then {
        for "_b" from 1 to (_x get "numBlades") do { _blades pushBack [0, 0.0] };
    };
    _blades
}];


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
// What a degree more collective adds to a main rotor's thrust, N, its induced flow settled
_heli setVariable ["bmkhs_rotorThrustPerDeg",   _rotors apply { 0.0 }];
// Coning, deg, and its rate, rad/s, one per rotor. A main rotor starts on its droop stop
_heli setVariable ["bmkhs_rotorCone",     _rotors apply { -(_x get "droopAngle") }];
_heli setVariable ["bmkhs_rotorConeRate", _rotors apply { 0.0 }];
// Disc tilt: {tail up, advancing side up} rad and their rates, rad/s, one set per rotor
_heli setVariable ["bmkhs_rotorFlap", _rotors apply { [0.0, 0.0, 0.0, 0.0] }];

// Blade pitch, deg: {mean, fore and aft cyclic, lateral cyclic}, one set per rotor
_heli setVariable ["bmkhs_rotorFeather", _rotors apply { [0.0, 0.0, 0.0] }];

_heli setVariable ["bmkhs_rotorConfigured", _numRotors > 0 && {_missing isEqualTo []}];
if (_numRotors < 1 || {_missing isNotEqualTo []}) then {
    if (_missing isEqualTo []) then { _missing = ["numRotors"] };
    (format ["[BMKHS] ROTOR CONFIG ERROR: helisim_rotor.hpp is missing %1. The rotors do nothing.", _missing joinString ", "]) call bmkhs_fnc_utilConfigError;
};
