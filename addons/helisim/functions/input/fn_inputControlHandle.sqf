/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputControlHandle

Description:
    Dispatches HeliSim's discrete flight-control actions - force trim, beep
    trim, hold modes, the flight director, the sticky-input interrupt, and the parking brake
    and tail wheel lock toggles. Bound from Core's CfgUserActions; a cockpit control calls it
    with the same action name.

Parameters:
    _name  - Action name [String]
    _state - Pressed [Bool]
    _heli  - The helicopter [Object, default the player's]

Returns:
    Nothing
---------------------------------------------------------------------------- */
params ["_name", "_state", ["_heli", vehicle player]];

if !(_heli getVariable ["bmkhs_initialised", false]) exitWith {};

//The SQF or the DLL - fn_coreUpdate switches at its next frame
if (_name == "bmkhs_coreToggle") exitWith {
    //One for the whole game: in single player this machine is the server, in multiplayer CBA lets an admin alone
    if (_state) then { ["bmkhs_useDll", !bmkhs_useDll, 0, "server"] call CBA_settings_fnc_set };
};

//The BET main rotor's lift differential, on or off - fn_rotorBlade
if (_name == "bmkhs_liftDifferentialToggle") exitWith {
    if (!_state) exitWith {};
    private _on = !bmkhs_liftDifferential;
    ["bmkhs_liftDifferential", _on, 0, "server"] call CBA_settings_fnc_set;
    private _is = ["OFF", "ON"] select _on;
    systemChat format ["Lift differential %1", _is];
    diag_log text format ["[BMKHS] LIFT DIFFERENTIAL %1 at %2 s", _is, CBA_missionTime toFixed 2];
};

//Wheels - on the press, step the brake control, or each castoring wheel's lock; the seat is checked there
if (_name in ["bmkhs_parkingBrake", "bmkhs_tailWheelLock"]) exitWith {
    if (!_state) exitWith {};
    //Defaults: another seat's machine builds its copy of the config on its first frame
    private _ctls = if (_name == "bmkhs_parkingBrake") then {
        [(_heli getVariable ["bmkhs_wheelSettings", createHashMap]) getOrDefault ["brakeControl", ""]]
    } else {
        (_heli getVariable ["bmkhs_wheels", []]) apply {_x get "lockControl"}
    };
    { [_x, "+1", _heli] call bmkhs_fnc_controlCrewSet } forEach ((_ctls arrayIntersect _ctls) - [""]);
};

//On the DLL the trim, the holds and the director are its own
if (_heli getVariable ["bmkhs_coreDll", false] && {!(_name in ["bmkhs_stickyInterrupt", "bmkhs_ctrlVisToggle"])}) exitWith {
    //The switches held are the pilot's
    if (_state && {_name in ["bmkhs_beepTrimForward", "bmkhs_beepTrimBackward", "bmkhs_beepTrimLeft", "bmkhs_beepTrimRight", "bmkhs_altBeepUp", "bmkhs_altBeepDn"]}
        && {currentPilot _heli != player}) exitWith {};
    (["control", [_heli getVariable "bmkhs_dllId", _name, _state]] call bmkhs_fnc_dllCall) params ["_ok", "_answer"];
    if (_ok) then { [_heli, (parseSimpleArray _answer) select 1] call bmkhs_fnc_dllApply };
    //The keyboard's own input is read here, so it is cleared here too
    if (_name == "bmkhs_forceTrimPanic" && {!_state}) then { [_heli] call bmkhs_fnc_trimForceReset };
};

//Flight director - mode toggles, target steps and syncs, on the press
private _fdMode = createHashMapFromArray [
    ["bmkhs_fdRalt", "ralt"], ["bmkhs_fdAlt", "alt"], ["bmkhs_fdAltp", "altp"], ["bmkhs_fdIas", "ias"],
    ["bmkhs_fdHdg", "hdg"], ["bmkhs_fdNav", "nav"], ["bmkhs_fdHvr", "hvr"]
];
private _fdStep = createHashMapFromArray [
    ["bmkhs_fdRaltUp", ["ralt", 1]], ["bmkhs_fdRaltDn", ["ralt", -1]],
    ["bmkhs_fdAltUp",  ["alt",  1]], ["bmkhs_fdAltDn",  ["alt",  -1]],
    ["bmkhs_fdAltpUp", ["altp", 1]], ["bmkhs_fdAltpDn", ["altp", -1]],
    ["bmkhs_fdIasUp",  ["ias",  1]], ["bmkhs_fdIasDn",  ["ias",  -1]],
    ["bmkhs_fdHdgUp",  ["hdg",  1]], ["bmkhs_fdHdgDn",  ["hdg",  -1]]
];
private _fdSync = createHashMapFromArray [
    ["bmkhs_fdRaltSync", "ralt"], ["bmkhs_fdAltSync", "alt"], ["bmkhs_fdAltpSync", "altp"],
    ["bmkhs_fdIasSync", "ias"], ["bmkhs_fdHdgSync", "hdg"]
];
if (_state && {_name in _fdMode}) exitWith { [_heli, _fdMode get _name] call bmkhs_fnc_fmcFdMode };
if (_state && {_name in _fdStep}) exitWith { ([_heli] + (_fdStep get _name)) call bmkhs_fnc_fmcFdStep };
if (_state && {_name in _fdSync}) exitWith { [_heli, _fdSync get _name] call bmkhs_fnc_fmcFdSync };

//Beep trim - held, both edges; {axis, sign}, roll + = left
private _beep = createHashMapFromArray [
    ["bmkhs_beepTrimForward", [0, 1]], ["bmkhs_beepTrimBackward", [0, -1]],
    ["bmkhs_beepTrimLeft",    [1, 1]], ["bmkhs_beepTrimRight",    [1, -1]]
];
if (_name in _beep) exitWith { ([_heli, _name] + (_beep get _name) + [_state]) call bmkhs_fnc_trimBeepKey };

//Altitude beep - held, both edges; fn_fmcAltitudeHold moves the reference
if (_name in ["bmkhs_altBeepUp", "bmkhs_altBeepDn"]) exitWith {
    if (!local _heli) exitWith {};
    if (!_state) exitWith {
        _heli setVariable ["bmkhs_altBeepHeld", []];
        //Published on release
        _heli setVariable ["bmkhs_altHoldDesiredAlt", _heli getVariable "bmkhs_altHoldDesiredAlt", true];
    };
    if (currentPilot _heli != player) exitWith {};
    //{sign, pressed at, stepped}
    _heli setVariable ["bmkhs_altBeepHeld", [[-1, 1] select (_name == "bmkhs_altBeepUp"), CBA_missionTime, false]];
};

if (_state) then {
    switch (_name) do {
        case "bmkhs_forceTrim":          { [_heli] call bmkhs_fnc_trimForceHold; };
        case "bmkhs_holdModeAltitude":   { [_heli, true] call bmkhs_fnc_fmcAltitudeHoldEnable; };
        case "bmkhs_holdModeAttitude":   { [_heli, true] call bmkhs_fnc_fmcAttitudeHoldEnable; };
        case "bmkhs_holdModesOff":       { [_heli] call bmkhs_fnc_fmcHoldModesDisable; };
        case "bmkhs_stickyInterrupt":    { [_heli, true] call bmkhs_fnc_stickyInterrupt; };
        case "bmkhs_ctrlVisToggle":      { [_heli] call bmkhs_fnc_ctrlVisToggle; };
    };
} else {
    switch (_name) do {
        case "bmkhs_forceTrim":          { [_heli] call bmkhs_fnc_trimForceRelease; };
        case "bmkhs_forceTrimPanic":     { [_heli] call bmkhs_fnc_trimForceReset; };
        case "bmkhs_stickyInterrupt":    { [_heli, false] call bmkhs_fnc_stickyInterrupt; };
    };
};
