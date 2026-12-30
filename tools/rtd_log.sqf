//Flight recorder for a VANILLA helicopter on Arma's Advanced Flight Model (RotorLib): what its rotors and engines
//do against the pilot's controls, 20 times a second, to the RPT. Debug console, LOCAL EXEC. Run again to stop.
//  RTDLOG_INFO - aircraft, weights, engines, weather       RTDLOG_CFG - the config rows that name an XML file
//  RTDLOG_XML  - that file, if the game hands it over: the rotor's settings, its lift and drag tables
//  RTDLOG_HDR  - the column names                          RTDLOG     - one row, arrays as a|b|c
if (!isNil "bmkhs_rtdLogEH") exitWith {
    removeMissionEventHandler ["EachFrame", bmkhs_rtdLogEH];
    bmkhs_rtdLogEH = nil;
    diag_log text "RTDLOG_END";
    hint "RTD log stopped";
};

private _veh = vehicle player;
if !(_veh isKindOf "Helicopter") exitWith { hint "Get in a helicopter first" };
if !(isObjectRTD _veh) exitWith {
    hint format ["%1 is not on the Advanced Flight Model.\nTurn it on in the game options, then start the mission again.\nAdvanced Flight Model on now: %2", typeOf _veh, difficultyEnabledRTD];
};

//A value as text: numbers to 4 places, an array's elements between | marks
bmkhs_rtdLogText = {
    if (_this isEqualType 0) exitWith { _this toFixed 4 };
    if (_this isEqualType []) exitWith { (_this apply { if (isNil "_x") then { "nil" } else { _x call bmkhs_rtdLogText } }) joinString "|" };
    if (_this isEqualType true) exitWith { str ([0, 1] select _this) };
    str _this
};

private _cfg = configOf _veh;
diag_log text ("RTDLOG_INFO," + ([
    "type=" + typeOf _veh,
    "name=" + getText (_cfg >> "displayName"),
    "engines=" + str (numberOfEnginesRTD _veh),
    "targetRpm=" + ((getEngineTargetRPMRTD _veh) call bmkhs_rtdLogText),
    "weightKg fuselage|crew|fuel|custom|weapons=" + ((weightRTD _veh) call bmkhs_rtdLogText),
    "massKg=" + ((getMass _veh) toFixed 1),
    "autoTrim=" + ((isAutoTrimOnRTD _veh) call bmkhs_rtdLogText),
    "airDensity=" + ((airDensityRTD ((getPosASL _veh) select 2)) call bmkhs_rtdLogText),
    "wind=" + (wind call bmkhs_rtdLogText),
    "world=" + worldName
] joinString ","));

//The flight model's own file, named in the aircraft's config or a class in it
{
    private _path = getText _x;
    diag_log text format ["RTDLOG_CFG,%1=%2", configName _x, _path];
    if (fileExists _path) then {
        {
            private _line = _x;
            while { count _line > 900 } do {
                diag_log text ("RTDLOG_XML," + (_line select [0, 900]));
                _line = _line select [900];
            };
            diag_log text ("RTDLOG_XML," + _line);
        } forEach ((loadFile _path) splitString (toString [10, 13]));
    } else {
        diag_log text "RTDLOG_XML,the game does not hand this file over";
    };
} forEach flatten (([_cfg] + configProperties [_cfg, "isClass _x", true]) apply { configProperties [_x, "isText _x && {'.xml' in toLower (getText _x)}", true] });

diag_log text ("RTDLOG_CFG,classes=" + ((configProperties [_cfg, "isClass _x", true] apply { configName _x }) joinString "|"));

diag_log text ("RTDLOG_HDR," + ([
    "t", "kts", "altAglM", "vsFpm", "g", "pitch", "bank", "hdg", "pitchRateDps", "rollRateDps", "yawRateDps",
    "velRight", "velFwd", "velUp", "collective", "cycFwd", "cycBack", "cycLeft", "cycRight", "pedalLeft", "pedalRight", "trimOffset",
    "engTorqueNm", "engPowerW", "engRpm", "engOn", "rotorRpm", "rotorForcesN", "wingForcesN", "rotorBrake", "autoTrim"
] joinString ","));

//The last row's: time, velocity, and when the screen was last written
bmkhs_rtdLogLast = [time, velocity _veh, 0];
bmkhs_rtdLogEH = addMissionEventHandler ["EachFrame", {
    _thisArgs params ["_veh"];
    if (!alive _veh || {vehicle player != _veh}) exitWith {
        removeMissionEventHandler ["EachFrame", _thisEventHandler];
        bmkhs_rtdLogEH = nil;
        diag_log text "RTDLOG_END";
        hint "RTD log stopped";
    };
    bmkhs_rtdLogLast params ["_wasTime", "_wasVel", "_wasHint"];
    private _dt = time - _wasTime;
    if (isGamePaused || {_dt < 0.05}) exitWith {};

    //What the seat feels along the mast: the change in velocity, gravity put back
    private _vel = velocity _veh;
    private _g   = ((((_vel vectorDiff _wasVel) vectorMultiply (1.0 / _dt)) vectorAdd [0, 0, 9.80665]) vectorDotProduct (vectorUp _veh)) / 9.80665;
    bmkhs_rtdLogLast = [time, _vel, _wasHint];

    (_veh call BIS_fnc_getPitchBank) params ["_pitch", "_bank"];
    private _velModel = velocityModelSpace _veh;
    private _kts      = (vectorMagnitude _velModel) * 1.94384;
    private _coll     = collectiveRTD _veh;
    private _torque   = enginesTorqueRTD _veh;
    private _rotorRpm = rotorsRpmRTD _veh;

    private _row = [time, _kts, (getPos _veh) select 2, (_vel select 2) * 196.85, _g, _pitch, _bank, getDir _veh]
        + ((angularVelocityModelSpace _veh) apply { deg _x })
        + _velModel
        + [_coll]
        + (["HeliCyclicForward", "HeliCyclicBack", "HeliCyclicLeft", "HeliCyclicRight", "HeliRudderLeft", "HeliRudderRight"] apply { inputAction _x })
        + [getTrimOffsetRTD _veh, _torque, enginesPowerRTD _veh, enginesRpmRTD _veh, enginesIsOnRTD _veh, _rotorRpm, rotorsForcesRTD _veh, wingsForcesRTD _veh]
        + [getRotorBrakeRTD _veh, isAutoTrimOnRTD _veh];
    diag_log text ("RTDLOG," + ((_row apply { if (isNil "_x") then { "nil" } else { _x call bmkhs_rtdLogText } }) joinString ","));

    //On screen, to fly by
    if (time - _wasHint >= 0.2) then {
        bmkhs_rtdLogLast set [2, time];
        hintSilent format ["RTD LOG - RUNNING\n%1 kt   %2 g\ncollective %3\nengine torque %4 Nm\nrotor %5 rpm\n\nRun the script again to stop it.",
            _kts toFixed 0, _g toFixed 1, _coll toFixed 3, (_torque apply { _x toFixed 0 }) joinString " / ", (_rotorRpm select 0) toFixed 0];
    };
}, [_veh]];

hint format ["RTD log running on %1", typeOf _veh];
