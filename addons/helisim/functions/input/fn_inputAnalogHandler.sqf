params ["_name", "_value", ["_heli", vehicle player]];
//Gate on HeliSim being initialised, not on an airframe class - Core is airframe-agnostic
if !(_heli getVariable ["bmkhs_initialised", false]) exitWith {};

//Flight director targets. The value is a fraction, 0..1, of the target's declared range - so
//an axis and a cockpit knob are the same input.
private _fdTarget = createHashMapFromArray [
    ["bmkhs_fdRaltTarget", "ralt"], ["bmkhs_fdAltTarget", "alt"], ["bmkhs_fdAltpTarget", "altp"],
    ["bmkhs_fdIasTarget", "ias"], ["bmkhs_fdHdgTarget", "hdg"]
];
if (_name in _fdTarget) exitWith {
    if (_heli getVariable ["bmkhs_coreDll", false]) exitWith {
        (["analog", [_heli getVariable "bmkhs_dllId", _name, _value]] call bmkhs_fnc_dllCall) params ["_ok", "_answer"];
        if (_ok) then { [_heli, (parseSimpleArray _answer) select 1] call bmkhs_fnc_dllApply };
    };
    private _t = ((((_heli getVariable "bmkhs_fmc") getOrDefault ["FlightDirector", createHashMap]) getOrDefault ["targets", createHashMap])
        getOrDefault [_fdTarget get _name, []]);
    if (_t isNotEqualTo []) then {
        [_heli, _fdTarget get _name, (([[[0, _t select 0], [1, _t select 1]], _value] call bmkhs_fnc_mathLinearInterp) select 1)] call bmkhs_fnc_fmcFdTarget;
    };
};

//Cyclic and pedal binds: [scheme, axis]
private _binds = createHashMapFromArray [
     ["bmkhs_hotasGamepadPitchForward",  ["hotasGamepad", "pitch"]]
    ,["bmkhs_hotasGamepadPitchBackward", ["hotasGamepad", "pitch"]]
    ,["bmkhs_hotasGamepadRollLeft",      ["hotasGamepad", "roll"]]
    ,["bmkhs_hotasGamepadRollRight",     ["hotasGamepad", "roll"]]
    ,["bmkhs_hotasPedalLeft",            ["hotas", "pedal"]]
    ,["bmkhs_hotasPedalRight",           ["hotas", "pedal"]]
    ,["bmkhs_mousePitchForward",  ["mouse", "pitch"]]
    ,["bmkhs_mousePitchBackward", ["mouse", "pitch"]]
    ,["bmkhs_mouseRollLeft",      ["mouse", "roll"]]
    ,["bmkhs_mouseRollRight",     ["mouse", "roll"]]
    ,["bmkhs_mousePedalLeft",     ["mouse", "pedal"]]
    ,["bmkhs_mousePedalRight",    ["mouse", "pedal"]]
];
if (_name in _binds) exitWith {
    (_binds get _name) params ["_scheme", "_axis"];
    //The mouse is on the camera, not the controls
    if (_scheme == "mouse" && {call bmkhs_fnc_inputMouseOnCamera}) exitWith { _heli setVariable [_name + "Out", 0.0] };

    private _devices = [];
    {
        if ("JOYSTICK_AXIS" in (_x select 0 select 1)) then {
            _devices pushBackUnique _x;
        };
    } forEach actionKeysEx _name;

    private _out = if (_devices isEqualTo []) then { 1.0; } else {1.0 / (count _devices); };
    _out         = (([[[0.0, 0.0], [_out, 1.0]], _value] call bmkhs_fnc_mathLinearInterp) select 1);
    _heli setVariable [_name + "Out", _out];
    [_heli, _axis, _scheme] call bmkhs_fnc_inputScheme;
};

private _heliCollectiveRaiseOut = _heli getVariable "bmkhs_heliCollectiveRaiseOut";
private _heliCollectiveLowerOut = _heli getVariable "bmkhs_heliCollectiveLowerOut";

//When button pressed
switch (_name) do {
    case "bmkhs_collectiveUp": {
        private _heliCollectiveRaiseDevices = [];
        {
            if ("JOYSTICK_AXIS" in (_x select 0 select 1)) then {
                _heliCollectiveRaiseDevices pushBackUnique _x;
            };
        } forEach actionKeysEx "bmkhs_collectiveUp";

        _heliCollectiveRaiseOut = if (_heliCollectiveRaiseDevices isEqualTo []) then { 1.0; } else {1.0 / (count _heliCollectiveRaiseDevices); };
        _heliCollectiveRaiseOut = (([[[0.0, 0.0], [_heliCollectiveRaiseOut, 1.0]], _value] call bmkhs_fnc_mathLinearInterp) select 1);

        _heli setVariable ["bmkhs_heliCollectiveRaiseOut", _heliCollectiveRaiseOut];
        [_heli, "collective", "hotas"] call bmkhs_fnc_inputScheme;
    };
    case "bmkhs_collectiveDn": {
        private _heliCollectiveLowerDevices = [];
        {
            if ("JOYSTICK_AXIS" in (_x select 0 select 1)) then {
                _heliCollectiveLowerDevices pushBackUnique _x;
            };
        } forEach actionKeysEx "bmkhs_collectiveDn";

        _heliCollectiveLowerOut = if (_heliCollectiveLowerDevices isEqualTo []) then { 1.0; } else {1.0 / (count _heliCollectiveLowerDevices); };
        _heliCollectiveLowerOut = (([[[0.0, 0.0], [_heliCollectiveLowerOut, 1.0]], _value] call bmkhs_fnc_mathLinearInterp) select 1);

        _heli setVariable ["bmkhs_heliCollectiveLowerOut", _heliCollectiveLowerOut];
        [_heli, "collective", "hotas"] call bmkhs_fnc_inputScheme;
    };
};
