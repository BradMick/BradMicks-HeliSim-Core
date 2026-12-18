/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_simpleRotorVariables

Description:
    Loads the simple rotor configuration and initialises rotor state.

    Each rotor becomes one hashmap keyed by the config's own property names, so
    adding a knob to the config means naming it in the field list below and
    nothing else - no positional argument to keep in sync, and no second copy of
    the name to go stale.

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

//Fields read straight off the rotor's class. The key a reader asks for IS the config
//property name, so grepping a knob finds the config, this list and every use of it.
private _numFields = [
     "numBlades"
   , "mastLength"
   , "gearRatio"
   , "torqueTau"
   , "bladeRadius"
   , "bladeChord"
   , "bladeMass"
   , "hingeOffsetRatio"
   , "lonCyclicMin"
   , "lonCyclicMid"
   , "lonCyclicMax"
   , "latCyclicMin"
   , "latCyclicMid"
   , "latCyclicMax"
   , "collectivePitchMin"
   , "collectivePitchMax"
   , "gndEffValue"
   , "reacTqScalar"
   , "tandemPitchLiftCoef"
   , "lctTime"
];
private _arrFields   = ["pivot", "rotation", "controlMap"];
//{airspeed kt, value} rows - optional, held in m/s
private _ktFields    = ["sideForceCorrection"];
//Header row in kt, held in m/s
private _gridFields  = ["liftCoefTable", "dragCoefTable"];

private _numSimpleRotors = getNumber (_config >> "numSimpleRotors");
private _rotors          = [];

for "_i" from 1 to _numSimpleRotors do {
    private _r = (_config >> "SimpleRotors") >> format ["SimpleRotor%1%2", ["0", ""] select (_i > 9), _i];

    //Hashmap, not a positional array: adding or removing a field cannot silently shift
    //what every reader sees.
    private _rotor = createHashMap;

    //type and direction are named in the config, so nothing downstream assumes rotor 0 is
    //the main one or that every main turns the same way.
    _rotor set ["type", (["main", "tail", "propeller", "proprotor"] find (toLower getText (_r >> "type"))) max MAIN];
    _rotor set ["dir",  [CCW,  CW  ] select (toLower getText (_r >> "direction") == "cw")];
    _rotor set ["damageRole", getText (_r >> "damageRole")];
    //Where the rotor sits in the control scheme - declared, not inferred. -1 when not declared.
    _rotor set ["position", ["front", "rear", "left", "right", "top", "bottom"] find (toLower getText (_r >> "position"))];

    { _rotor set [_x, getNumber (_r >> _x)]; } forEach _numFields;
    { _rotor set [_x, getArray  (_r >> _x)]; } forEach _arrFields;
    { _rotor set [_x, (getArray (_r >> _x)) apply { [(_x select 0) * KNOTS_TO_MPS] + (_x select [1]) }]; } forEach _ktFields;

    //Never-exceed speed, kts - optional, 180 when not declared; held in m/s
    _rotor set ["vne", ([180, getNumber (_r >> "vne")] select (isNumber (_r >> "vne"))) * KNOTS_TO_MPS];

    //Authored grids, header row and all - the builder validates them and reports by name. A main rotor has none:
    //its blades' lift and drag come from their airfoil
    if ((_rotor get "type") != MAIN) then {
        {
            private _field = _x;
            private _grid  = getArray (_r >> _field);
            if (_grid isNotEqualTo [] && {(_grid select 0) isEqualType []}) then {
                _grid set [0, (_grid select 0) apply { if (_x isEqualType 0) then { _x * KNOTS_TO_MPS } else { _x } }];
            };
            _rotor set [_field, [_grid, format ["simple rotor %1 %2", _i - 1, _field]] call bmkhs_fnc_mathBuildInterpGrid];
        } forEach _gridFields;
    };

    //A main rotor's blades flap on their hinge, the stick and the collective are their pitch, and their section is an airfoil
    _rotor set ["airfoilTable", []];
    if ((_rotor get "type") == MAIN) then {
        if (!isNumber (_r >> "hingeOffsetRatio") || !isNumber (_r >> "lonCyclicMax") || !isNumber (_r >> "latCyclicMax")) then {
            (format ["[BMKHS] ROTOR CONFIG ERROR: simple rotor %1 declares no hingeOffsetRatio, lonCyclicMin / Mid / Max or latCyclicMin / Mid / Max. The cyclic does nothing.", _i - 1]) call bmkhs_fnc_utilConfigError;
        };
        if (!isNumber (_r >> "collectivePitchMin") || !isNumber (_r >> "collectivePitchMax") || !isText (_r >> "airfoil")) then {
            (format ["[BMKHS] ROTOR CONFIG ERROR: simple rotor %1 declares no airfoil, collectivePitchMin or collectivePitchMax. It makes no lift.", _i - 1]) call bmkhs_fnc_utilConfigError;
        };
        _rotor set ["airfoilTable", [_heli, getText (_r >> "airfoil"), format ["simple rotor %1", _i - 1]] call bmkhs_fnc_airfoilGet];
    };
    //Mean downwash, m/s - each frame's solve starts from the last
    _rotor set ["inducedVel", 0.0];
    //Disc flap, deg - {coning, back, side}; each frame's solve starts from the last, the first one settled
    _rotor set ["flapAngles", [0.0, 0.0, 0.0]];
    _rotor set ["flapSettled", false];

    //LCT schedule - tandem only, optional: built only where a rotor declares one. lctStroke is
    //the actuator's full travel, so lctTime sets its rate.
    private _lct = getArray (_r >> "lctSchedule");
    _rotor set ["lctSchedule", []];
    _rotor set ["lctStroke", 0.0];
    if (_lct isNotEqualTo []) then {
        _rotor set ["lctSchedule", [_lct, format ["simple rotor %1 lctSchedule", _i - 1]] call bmkhs_fnc_mathBuildInterpGrid];
        private _vals = [];
        { _vals append (_x select [1]) } forEach (_lct select [1]);
        _rotor set ["lctStroke", (selectMax _vals) - (selectMin _vals)];
    };

    _rotors pushBack _rotor;
};

_heli setVariable ["bmkhs_numSimpleRotors", _numSimpleRotors];
_heli setVariable ["bmkhs_simpleRotors",    _rotors];
//How the controls reach the rotors - conventional when not declared
_heli setVariable ["bmkhs_controlScheme",   (["conventional", "tandem", "coaxial", "tiltrotor", "compound"] find (toLower getText (_config >> "controlScheme"))) max CONVENTIONAL];
//{normal low, normal high, high rotor, maximum}
_heli setVariable ["bmkhs_nrLimits",        getArray (_config >> "nrLimits")];
//Gross mass the rotor tables were fitted at, kg - 0 when not declared, and lift takes no weight adjustment
_heli setVariable ["bmkhs_fitGrossMass",    getNumber (_config >> "fitGrossMass")];
//Cyclic lift coefficients against collective - {scale at the floor, collective at the floor, collective at full}.
//Empty when not declared, and they do not fade. Wheels declared without it is a config error.
private _cyclicFade = getArray (_config >> "cyclicFade");
if (count _cyclicFade != 3) then {
    if (isClass (_config >> "Wheels")) then {
        "[BMKHS] ROTOR CONFIG ERROR: Wheels declared but cyclicFade[] {scale at floor, collective at floor, collective at full} is missing. Cyclic authority does not fade." call bmkhs_fnc_utilConfigError;
    };
    _cyclicFade = [];
};
_heli setVariable ["bmkhs_cyclicFade",      _cyclicFade];
//Drivetrain drag - constant torque, as a fraction of each engine's 100% torque. 0 when not declared
_heli setVariable ["bmkhs_drivetrainDrag",  getNumber (_config >> "drivetrainDrag")];

//Live state - seeded because the torque filter and the transmission read these before
//anything has written them.
_heli setVariable ["bmkhs_reqEngTorque",   [0.0, 0.0]];
_heli setVariable ["bmkhs_reqEngTorqueInstant", _rotors apply { 0.0 }];
_heli setVariable ["bmkhs_rtrThrust",      [0.0, 0.0]];
_heli setVariable ["bmkhs_rtrMoi",         [0.0, 0.0]];
_heli setVariable ["bmkhs_rtrAzimuth",     _rotors apply { 0.0 }];
_heli setVariable ["bmkhs_rtrImbalance",   _rotors apply { 0.0 }];
//Per main rotor blade: [failure mode, track error]
_heli setVariable ["bmkhs_bladeState",     _rotors apply {
    private _blades = [];
    if ((_x get "type") == MAIN) then {
        for "_b" from 1 to (_x get "numBlades") do { _blades pushBack [0, 0.0] };
    };
    _blades
}];
