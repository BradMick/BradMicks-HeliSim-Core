/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputScheme

Description:
    The hand-off: which control scheme has an axis. The keys take it on a press
    or a release. A stick, pedal, lever or mouse takes it once it has moved
    INPUT_TAKE_TRAVEL from where it rested when another scheme last took the
    axis; until then nothing changes, so a jittering axis takes nothing. The
    scheme that has the axis keeps it, however little it moves.

    Called by the bind handlers with the bind's new value already on the aircraft.

Parameters:
    _heli   - The helicopter [Unit]
    _axis   - pitch, roll, pedal or collective [String]
    _scheme - The scheme used: kb, hotasGamepad or mouse on the cyclic, kbGamepad,
              hotas or mouse on the pedals, kb or hotas on the collective [String]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_axis", "_scheme"];
#include "\bmkhs_helisim\functions\core\core.hpp"

//The axis's name in its variables, its schemes that are not keys, and each of those's position, -1..1
private _name     = "";
private _analog   = [];
private _position = {};
switch (_axis) do {
    case "pitch": {
        _name     = "Pitch";
        _analog   = ["hotasGamepad", "mouse"];
        _position = { (_heli getVariable ("bmkhs_" + _this + "PitchForwardOut")) - (_heli getVariable ("bmkhs_" + _this + "PitchBackwardOut")) };
    };
    case "roll": {
        _name     = "Roll";
        _analog   = ["hotasGamepad", "mouse"];
        _position = { (_heli getVariable ("bmkhs_" + _this + "RollLeftOut")) - (_heli getVariable ("bmkhs_" + _this + "RollRightOut")) };
    };
    case "pedal": {
        _name     = "Pedal";
        _analog   = ["hotas", "mouse"];
        _position = { (_heli getVariable ("bmkhs_" + _this + "PedalRightOut")) - (_heli getVariable ("bmkhs_" + _this + "PedalLeftOut")) };
    };
    case "collective": {
        _name     = "Collective";
        _analog   = ["hotas"];
        _position = { (_heli getVariable "bmkhs_heliCollectiveRaiseOut") - (_heli getVariable "bmkhs_heliCollectiveLowerOut") };
    };
};

if (_scheme in _analog) then {
    private _has = if (_axis == "collective") then {
        ["hotas", "kb"] select bmkhs_keyboardCollective
    } else {
        missionNamespace getVariable ("bmkhs_" + _axis + "Scheme")
    };
    if (_scheme == _has) exitWith { _scheme = "" };
    if (abs ((_scheme call _position) - (_heli getVariable ("bmkhs_" + _scheme + _name + "Rest"))) < INPUT_TAKE_TRAVEL) then { _scheme = "" };
};
if (_scheme == "") exitWith {};

//It takes the axis. The others rest where they are now.
{
    if (_x != _scheme) then { _heli setVariable ["bmkhs_" + _x + _name + "Rest", _x call _position] };
} forEach _analog;
if (_axis == "collective") then {
    bmkhs_keyboardCollective = _scheme == "kb";
} else {
    missionNamespace setVariable ["bmkhs_" + _axis + "Scheme", _scheme];
};
