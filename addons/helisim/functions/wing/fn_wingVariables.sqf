/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_wingVariables

Description:
    Loads the per-wing configuration: every class in Wings, so an aircraft
    declares as many lifting surfaces as it has - wings, fins, stabilators - or
    none at all.

    Each surface becomes one hashmap keyed by the config's own property names, so
    adding a field to the config means naming it in the list below and nothing
    else - no positional argument to keep in sync.

Parameters:
    _heli   - The helicopter to get information from [Unit].
    _config - The aircraft's HeliSim config [Config].

Returns:
    Nothing
---------------------------------------------------------------------------- */
params ["_heli", "_config"];
#include "\bmkhs_helisim\functions\core\core.hpp"

//Fields read straight off the surface's class. The key a reader asks for IS the config
//property name, so grepping a knob finds the config, this list and every use of it.
private _numFields = [
     "numElements"
   , "chordLinePos"
];
private _arrFields  = ["panels"];
private _textFields = ["name", "facing", "airfoil"];

private _wings = [];

//Panels are Object Builder positions; Arma's model frame is offset from those by boundingCenter.
private _modelOffset = boundingCenter _heli;

{
    private _w = _x;
    private _i = _forEachIndex + 1;

    //Hashmap, not a positional array: adding or removing a field cannot silently shift
    //what every reader sees.
    private _wing = createHashMap;

    { _wing set [_x, getNumber (_w >> _x)]; } forEach _numFields;
    { _wing set [_x, getArray  (_w >> _x)]; } forEach _arrFields;
    { _wing set [_x, getText   (_w >> _x)]; } forEach _textFields;
    _wing set ["facing", toLower (_wing get "facing")];
    //What of the main rotor's induced flow reaches it, by the wake's skew and the disc's tilt aft, deg - optional
    //One table: its header the tilts, each row the skew, the share down at each tilt, then the share aft
    private _wake  = getArray (_w >> "rotorWake");
    private _tilts = (count (_wake param [0, []])) - 1;
    {
        _x params ["_part", "_from"];
        _wing set [_part, if (_wake isEqualTo []) then { [] } else {
            [_wake apply { [_x select 0] + (_x select [[_from, 1] select ((_x select 0) isEqualType ""), _tilts]) }, "rotorWake"] call bmkhs_fnc_mathBuildInterpGrid
        }];
    } forEach [["rotorWakeDown", 1], ["rotorWakeAft", 1 + _tilts]];
    //Dynamic pressure ratio - optional, 1.0 when not declared
    _wing set ["dynPressureRatio", [1.0, getNumber (_w >> "dynPressureRatio")] select (isNumber (_w >> "dynPressureRatio"))];
    _wing set ["panels", (_wing get "panels") apply { _x apply { _x vectorDiff _modelOffset } }];
    //The surface acts as one: its summed area at its area-weighted center
    _wing set ["elements", [[[_wing get "panels", _wing get "facing", _wing get "numElements", _wing get "chordLinePos"] call bmkhs_fnc_aeroSurface] call bmkhs_fnc_aeroSurfaceGroup]];

    //The surface NAMES itself, so a table or a readout says "vertical fin" rather than
    //wing 3.
    private _name = _wing get "name";
    if (_name isEqualTo "") then { _name = format ["wing %1", _i]; _wing set ["name", _name]; };

    //Section resolved once at init, not per element per frame.
    _wing set ["airfoilTable", [_heli, _wing get "airfoil", _name] call bmkhs_fnc_airfoilGet];

    //The stabilator's incidence by collective and airspeed, header row in kt - held in m/s
    if (_name == "stabilator") then {
        private _grid = getArray (_w >> "heliSimStabTable");
        if (_grid isNotEqualTo [] && {(_grid select 0) isEqualType []}) then {
            _grid set [0, (_grid select 0) apply { if (_x isEqualType 0) then { _x * KNOTS_TO_MPS } else { _x } }];
        };
        _wing set ["heliSimStabTable", [_grid, "heliSimStabTable"] call bmkhs_fnc_mathBuildInterpGrid];
    };

    _wings pushBack _wing;
} forEach ("true" configClasses (_config >> "Wings"));

_heli setVariable ["bmkhs_numWings", count _wings];
_heli setVariable ["bmkhs_wings",    _wings];

[_heli, "bmkhs_stabilatorPosition", 0.0, true] call bmkhs_fnc_utilSeed;
