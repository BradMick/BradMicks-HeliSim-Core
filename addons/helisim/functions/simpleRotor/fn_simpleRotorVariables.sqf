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
   , "pitchFlapMin"
   , "pitchFlapMid"
   , "pitchFlapMax"
   , "rollFlapMin"
   ,  "rollFlapMid"
   ,  "rollFlapMax"
   , "coneAngle"
   , "gndEffValue"
   , "reacTqScalar"
   , "autoTorque"
   , "tandemPitchLiftCoef"
   , "tandemYawLiftCoef"
   , "lctTime"
   , "pitchRate"
   , "rollRate"
   , "yawRate"
];
private _arrFields   = ["pivot", "rotation", "controlMap"];
//{airspeed kt, value} rows - optional, held in m/s
private _ktFields    = ["sideForceCorrection"];
//Header row in kt, held in m/s
private _gridFields  = ["liftCoefTable", "dragCoefTable"];
//The cyclic's, by collective and airspeed, each cell {-1 stick, +1 stick} - main rotors only
private _cyclicFields = ["rollLiftCoefTable", "pitchLiftCoefTable"];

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
    //Autorotation torque, per fpm of descent - held per m/s
    _rotor set ["autoTorque", (_rotor get "autoTorque") * MPS_TO_FPM];

    //Never-exceed speed, kts - optional, 180 when not declared; held in m/s
    _rotor set ["vne", ([180, getNumber (_r >> "vne")] select (isNumber (_r >> "vne"))) * KNOTS_TO_MPS];

    //Authored grids, header row and all - the builder validates them and reports by name.
    {
        private _field = _x;
        private _grid  = getArray (_r >> _field);
        if (_grid isNotEqualTo [] && {(_grid select 0) isEqualType []}) then {
            _grid set [0, (_grid select 0) apply { if (_x isEqualType 0) then { _x * KNOTS_TO_MPS } else { _x } }];
        };
        _rotor set [_field, [_grid, format ["simple rotor %1 %2", _i - 1, _field]] call bmkhs_fnc_mathBuildInterpGrid];
    } forEach _gridFields;

    if ((_rotor get "type") == MAIN) then {
        //The cyclic's pairs, held as a grid a side: [-1 stick, +1 stick]. A cell that is not a pair is reported by the builder.
        {
            private _field = _x;
            private _grid  = getArray (_r >> _field);
            _rotor set [_field, [0, 1] apply {
                private _side = _x;
                private _half = _grid apply {
                    if (!(_x isEqualType []) || {_x isEqualTo []}) then { _x } else {
                        if ((_x select 0) isEqualType "") then {
                            _x apply { if (_x isEqualType 0) then { _x * KNOTS_TO_MPS } else { _x } }
                        } else {
                            [_x select 0] + ((_x select [1]) apply { if (_x isEqualType [] && {count _x == 2}) then { _x select _side } else { "" } })
                        }
                    }
                };
                [_half, format ["simple rotor %1 %2, each cell {-1 stick, +1 stick}", _i - 1, _field]] call bmkhs_fnc_mathBuildInterpGrid
            }];
        } forEach _cyclicFields;
    };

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
//The turn rates, deg/s: what the tables are tuned to at full control, and what a held key or full mouse travel asks
private _rates = [["Pitch", "pitchRate", MAIN], ["Roll", "rollRate", MAIN], ["Yaw", "yawRate", TAIL]] apply {
    _x params ["_axis", "_field", "_kind"];
    private _of   = _rotors select { (_x get "type") == _kind };
    private _rate = if (_of isEqualTo []) then { 0.0 } else { (_of select 0) get _field };
    if (_rate <= 0.0) then {
        format ["[BMKHS] ROTOR CONFIG ERROR: the %1 rotor's %2 is missing. The keys and mouse do nothing on that axis.", ["main", "tail"] select (_kind == TAIL), _field] call bmkhs_fnc_utilConfigError;
    };
    _heli setVariable ["bmkhs_rateCommand" + _axis + "RateHold", _rate];
    _heli setVariable ["bmkhs_rateCommand" + _axis + "RateTap",  _rate * RATECMD_TAP_SHARE];
    _rate
};
//Against what is typical of the aircraft's rateClass - to the RPT, once for each aircraft type. An open range has no top.
private _type = typeOf _heli;
if (isNil "bmkhs_ratesReported") then { bmkhs_ratesReported = createHashMap };
if !(_type in bmkhs_ratesReported) then {
    bmkhs_ratesReported set [_type, true];
    private _class = toLower getText (_config >> "rateClass");
    //{pitch low, high}, {roll}, {yaw}, open
    private _typical = switch (_class) do {
        case "cargo":   { [[10, 20], [20,  40], [20, 40], false] };
        case "utility": { [[20, 35], [40,  65], [40, 60], false] };
        case "light":   { [[30, 45], [50,  80], [50, 80], false] };
        case "attack":  { [[35, 55], [70, 110], [60, 95], true] };
        default         { [] };
    };
    private _lines = ["pitch", "roll", "yaw"] apply {
        private _axis = _x;
        private _rate = _rates select (["pitch", "roll", "yaw"] find _axis);
        if (_rate <= 0.0) then { format ["%1 not declared", _axis] } else {
            if (_typical isEqualTo []) then { format ["%1 %2", _axis, _rate] } else {
                (_typical select (["pitch", "roll", "yaw"] find _axis)) params ["_low", "_high"];
                private _open = _typical select 3;
                format ["%1 %2, typical %3 to %4%5: %6", _axis, _rate, _low, _high, ["", "+"] select _open,
                    if (_rate < _low) then { "under" } else { ["within", "over"] select (!_open && {_rate > _high}) }]
            }
        }
    };
    diag_log text format ["[BMKHS] TURN RATES %1, class %2, deg/s at full control: %3", _type, [_class, "not declared"] select (_class == ""), _lines joinString "; "];
};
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
