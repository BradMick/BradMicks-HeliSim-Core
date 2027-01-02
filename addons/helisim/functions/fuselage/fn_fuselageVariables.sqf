/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_fuselageVariables

Description:
    Loads the fuselage panel configuration: the top, side and front sets.

    Each set becomes one hashmap keyed by the config's own property names, and
    is found by its name rather than by position.

Parameters:
    _heli   - The helicopter to get information from [Unit].
    _config - The aircraft's HeliSim config [Config].

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_config"];

private _panelSets = createHashMap;

//One entry for every set
private _numElements  = getNumber (_config >> "numElements");
private _chordLinePos = getNumber (_config >> "chordLinePos");

//Panels are Object Builder positions; Arma's model frame is offset from those by boundingCenter.
private _modelOffset = boundingCenter _heli;

{
    private _p = _x;

    private _name   = getText (_p >> "name");
    private _facing = toLower getText (_p >> "facing");
    private _panels = (getArray (_p >> "panels")) apply { _x apply { _x vectorDiff _modelOffset } };

    //What of the main rotor's induced flow reaches it - optional, the top set's
    ([_p] call bmkhs_fnc_rotorWakeTables) params ["_wakeDown", "_wakeAft"];

    //Keyed by what the set IS, so nothing downstream assumes set 0 is the top.
    _panelSets set [_name, createHashMapFromArray [
        ["name",          _name],
        ["facing",        _facing],
        ["coefTable",     getArray (_p >> "coefTable")],
        ["dragCoefTable", getArray (_p >> "dragCoefTable")],
        ["rotorWakeDown", _wakeDown],
        ["rotorWakeAft",  _wakeAft],
        ["numElements",   _numElements],
        ["chordLinePos",  _chordLinePos],
        ["panels",        _panels],
        //The set acts as one: its summed area at its area-weighted center
        ["elements",      [[[_panels, _facing, _numElements, _chordLinePos] call bmkhs_fnc_aeroSurface] call bmkhs_fnc_aeroSurfaceGroup]]
    ]];
} forEach ("true" configClasses (_config >> "FuselagePanels"));

_heli setVariable ["bmkhs_fuselagePanels",       _panelSets];
