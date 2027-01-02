/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_airfoilVariables

Description:
    Loads the aircraft's airfoil sections into a hashmap keyed by name, so a
    rotor or wing names the section it uses rather than pointing at a position
    in a list.

    Reading these once at load matters: the lift and drag lookups run per blade
    element per frame, and the tables were previously fetched from config on
    every one of those calls.

    A rotor reads a section a blade at a time, so each is also held ready for
    bmkhs_fnc_airfoilCoefs: a {AoA, CL, CD} table for each Mach column, in two
    halves that share the row at no angle, so a read starts there and not at -180.

Parameters:
    _heli   - The helicopter to get information from [Unit].
    _config - The aircraft's HeliSim config [Config].

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_config"];

private _airfoils = createHashMap;
private _sections = createHashMap;

for "_i" from 1 to (getNumber (_config >> "numAirfoils")) do {
    private _a    = (_config >> "Airfoils") >> format ["Airfoil%1%2", ["0", ""] select (_i > 9), _i];
    private _name = getText (_a >> "name");

    if (_name == "") then {
        (format [
            "[BMKHS] AIRFOIL CONFIG ERROR: Airfoil%1 has no name and cannot be referenced.", _i
        ]) call bmkhs_fnc_utilConfigError;
    } else {
        if (_name in _airfoils) then {
            (format [
                "[BMKHS] AIRFOIL CONFIG ERROR: '%1' is declared more than once; the later one wins.", _name
            ]) call bmkhs_fnc_utilConfigError;
        };
        private _table = getArray (_a >> "table");
        private _machs = getArray (_a >> "mach");
        private _count = count _machs;
        _airfoils set [_name, _table];

        //A section by Mach is {AoA, a CL for each, a CD for each}
        private _columns = [_table];
        if (_count >= 2) then {
            _columns = [];
            for "_m" from 1 to _count do { _columns pushBack (_table apply {[_x select 0, _x select _m, _x select (_count + _m)]}) };
        };
        //The last row at or under no angle is in both halves. With none there, all of it is above
        private _over  = _table findIf {_x select 0 > 0};
        private _split = ([_over, count _table] select (_over < 0)) - 1;
        if (_split < 0) then {
            _sections set [_name, [_machs, -1e30, [], _columns, 0.0]];
        } else {
            //No lift on the line between that row and the next
            private _zeroLift = 0.0;
            if (_over > 0) then {
                private _from = (_columns select 0) select _split;
                private _to   = (_columns select 0) select _over;
                if ((_to select 1) != (_from select 1)) then {
                    _zeroLift = (_from select 0) - ((_from select 1) * ((_to select 0) - (_from select 0)) / ((_to select 1) - (_from select 1)));
                };
            };
            _sections set [_name, [_machs, _table select _split select 0, _columns apply {_x select [0, _split + 1]}, _columns apply {_x select [_split, count _x]}, _zeroLift]];
        };
    };
};

_heli setVariable ["bmkhs_airfoils", _airfoils];
//[mach[], [] for a low speed section; the angle the halves meet at; each column's table below it; and above it; the angle of no lift] - bmkhs_fnc_airfoilCoefs
_heli setVariable ["bmkhs_airfoilSections", _sections];
