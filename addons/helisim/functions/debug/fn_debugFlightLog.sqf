/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_debugFlightLog

Description:
    With the Flight Log setting on, writes the flight to the RPT 10 times a
    second as comma-separated BMKHSLOG lines. A BMKHSLOG_HDR line names the
    columns, once per aircraft and whenever the log is switched on.

    The RPT cuts a line at about 1020 characters, so a header or row longer
    than 900 goes out in pieces, split between columns: the first under its
    own tag, the rest as BMKHSLOG_HDR+ and BMKHSLOG+ lines that continue it.

Parameters:
    _heli - The helicopter [Object]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli"];
#include "\bmkhs_helisim\functions\core\core.hpp"

if (!bmkhs_flightLog) exitWith {
    _heli setVariable ["bmkhs_flightLogHdr", false];
    _heli setVariable ["bmkhs_frameCost", nil];
    _heli setVariable ["bmkhs_packCost", nil];
};
if (time < (_heli getVariable ["bmkhs_flightLogLast", -1]) + 0.1) exitWith {};
_heli setVariable ["bmkhs_flightLogLast", time];

private _fmc = _heli getVariable "bmkhs_fmc";
private _fd  = _fmc getOrDefault ["FlightDirector", createHashMap];
private _fdModes   = _fd getOrDefault ["modes", []];
private _fdTargets = keys (_fd getOrDefault ["targets", createHashMap]);
_fdTargets sort true;

//The aircraft's own damage roles, every member, and every component it declares - so a
//failure shows its whole chain: damage, what the solve made of it, what that took down
private _dmgPoints = _heli getVariable ["bmkhs_damagePoints", createHashMap];
private _roles     = keys _dmgPoints;
_roles sort true;
private _dmgCols   = [];
{
    private _role = _x;
    private _n    = count (_dmgPoints get _role);
    for "_i" from 0 to (_n - 1) do { _dmgCols pushBack [_role, _i, [_i + 1, ""] select (_n <= 1)] };
} forEach _roles;
//Drive parts whose damage Core keeps rather than a hitpoint
private _ownDmg = ((_heli getVariable ["bmkhs_sysTorqued", []]) select {(_x getOrDefault ["damageVar", ""]) != ""})
                    apply {[_x get "varName", _x get "damageVar"]};
private _sysVars = [];
{ { _sysVars pushBackUnique (_x get "varName") } forEach (_heli getVariable [_x, []]) }
    forEach ["bmkhs_sysProducers", "bmkhs_sysConverters", "bmkhs_sysStorage", "bmkhs_sysNamed", "bmkhs_sysConsumers"];

private _cols = [
    "t", "id", "type",
    "kts", "gsKts", "altFt", "radAltFt", "baroAltFt", "fatC", "pressHpa", "rho", "dewC", "windKts", "windFrom", "gustKts", "rainMmH", "rainC",
    "vsFpm", "pitch", "bank", "hdg", "betaG", "betaDeg",
    "pRateDps", "rRateDps", "yRateDps", "angAcc", "loadFactorG",
    "tq1", "tq2", "np1", "np2", "nr",
    "cyc", "cycLR", "pedal", "coll", "ftPitch", "ftRoll", "ftYaw", "pedalInL", "pedalInR",
    "pitchScheme", "rollScheme", "pedalScheme",
    "kbPitch", "kbRoll", "kbGamepadPedal", "hotasGamepadPitch", "hotasGamepadRoll", "hotasPedal",
    "mousePitch", "mouseRoll", "mousePedal",
    "sasP", "sasR", "sasY", "attP", "attR", "hdgY", "altC", "mixP", "mixR", "mixY",
    "sasAv", "attAv", "altAv", "hdgAv", "fdAv",
    "attOn", "attSub", "altOn", "altSub", "hdgOn", "hdgSub", "ftInt",
    "apOn", "apMode", "apHdgSet", "apHdg", "apPos",
    "rcPitchOn", "rcPitchRest", "rcPitchRef", "rcPitchCmd", "rcRollOn", "rcRollRest", "rcRollRef", "rcRollCmd", "rcYawOn", "rcYawCmd",
    "atMode", "atSpdKts", "atCyc", "atRoll",
    "pcState", "pcFpm", "pcRoom",
    "fdModes", "fdFpm", "fdWantPitch", "fdWantBank", "fdTqRoom",
    "engOn", "engState", "engOverspeed", "engTqTimer", "massKg", "com", "bc", "stabDeg", "rigidBody", "fps", "steps", "stepMs",
    "coreMs", "controlMs", "physicsMs", "frameMs", "gameMs",
    "stateMs", "fuelMassMs", "enginesMs", "systemsMs", "rotorsMs", "surfacesMs", "wheelsMs", "rigidBodyMs",
    "effectsMs", "displaysMs", "logMs", "readoutMs", "packMs", "core", "dllPackMs", "dllCallMs", "dllUnpackMs", "forces"
] + (_fdTargets apply {"tgt_" + _x})
  + (_dmgCols apply {"dmg_" + (_x select 0) + ([str (_x select 2), ""] select ((_x select 2) isEqualTo ""))})
  + (_ownDmg apply {"dmg_" + ((_x select 0) select [6])})
  + (_sysVars apply {"sys_" + (_x select [6])});

//Writes [tag, columns] as lines under 900 characters, the pieces after the first tagged tag+
private _logLines = {
    params ["_tag", "_items"];
    private _buf = [];
    private _len = 0;
    private _cont = "";
    {
        if (_len + (count _x) + 1 > 900 && {_buf isNotEqualTo []}) then {
            diag_log text (_tag + _cont + "," + (_buf joinString ","));
            _cont = "+";
            _buf = [];
            _len = 0;
        };
        _buf pushBack _x;
        _len = _len + (count _x) + 1;
    } forEach _items;
    diag_log text (_tag + _cont + "," + (_buf joinString ","));
};

if !(_heli getVariable ["bmkhs_flightLogHdr", false]) then {
    _heli setVariable ["bmkhs_flightLogHdr", true];
    ["BMKHSLOG_HDR", _cols] call _logLines;
};

private _f = { _this toFixed 3 };
private _b = { [0, 1] select _this };
(_heli call BIS_fnc_getPitchBank) params ["_pitch", "_bank"];
(_heli getVariable "bmkhs_angVelModelSpace") params ["_wx", "_wy", "_wz"];
(_heli getVariable "bmkhs_engPctTq") params [["_tq1", 0], ["_tq2", 0]];
(_heli getVariable "bmkhs_engPctNp") params [["_np1", 0], ["_np2", 0]];
(_fd getOrDefault ["log", [0, 0, 0, 0]]) params ["_climb", "_wantPitch", "_wantBank", "_tqRoom"];
//Every force generator's row this frame, summed per generator (a rotor's blades together):
//name:Fx|Fy|Fz|Mx|My|Mz, model space N and Nm about the CoM
private _dt     = (_heli getVariable "bmkhs_deltaTime") max 0.0001;
private _fNames = [];
private _fSums  = [];
{
    _x params ["_name", "_force", "_arm"];
    private _cut = _name find " blade";
    if (_cut >= 0) then { _name = _name select [0, _cut] };
    private _at = _fNames find _name;
    if (_at < 0) then { _fNames pushBack _name; _fSums pushBack [[0,0,0], [0,0,0]]; _at = (count _fNames) - 1 };
    (_fSums select _at) params ["_fAcc", "_mAcc"];
    private _fN = _force vectorMultiply (1 / _dt);
    _fSums set [_at, [_fAcc vectorAdd _fN, _mAcc vectorAdd (_arm vectorCrossProduct _fN)]];
} forEach (_heli getVariable ["bmkhs_dbgForces", []]);
private _forceItems = [];
{
    (_fSums select _forEachIndex) params ["_fv", "_mv"];
    _forceItems pushBack (_x + ":" + (((_fv + _mv) apply {_x toFixed 0}) joinString "|"));
} forEach _fNames;
//The DLL has summed its own
private _forces = if (_heli getVariable ["bmkhs_coreDll", false]) then { _heli getVariable ["bmkhs_dllForces", ""] } else { _forceItems joinString ";" };
//Every control scheme's own cyclic and pedal, whichever scheme has the axis, summed as
//fn_inputRead sums them: + forward, + left, + right pedal. [the cyclic's scheme, the pedal's]
private _schemeIn = [];
{
    _x params ["_cyclicScheme", "_pedalScheme"];
    private _in    = "bmkhs_" + _cyclicScheme;
    private _pedIn = "bmkhs_" + _pedalScheme;
    _schemeIn append [
        ((_heli getVariable (_in + "PitchForwardOut")) - (_heli getVariable (_in + "PitchBackwardOut"))) call _f,
        ((_heli getVariable (_in + "RollLeftOut"))     - (_heli getVariable (_in + "RollRightOut")))     call _f,
        ((_heli getVariable (_pedIn + "PedalRightOut")) - (_heli getVariable (_pedIn + "PedalLeftOut"))) call _f
    ];
} forEach [["kb", "kbGamepad"], ["hotasGamepad", "hotas"], ["mouse", "mouse"]];
//Per frame since the last row, ms: Core, its controls, its physics, the frame by the real clock and by
//game time, each part of Core, then the pack's own work as name:ms. fn_coreUpdate adds each part in the
//order it runs, bmkhs_fnc_debugPackCostAdd the pack's; empty on the first row after the log comes on.
private _cost      = _heli getVariable ["bmkhs_frameCost", []];
private _costItems = ["", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", "", ""];
if (_cost isNotEqualTo []) then {
    _cost params ["_frames", "_partSums", "_sinceTick", "_sinceTime"];
    _partSums params ["_state", "_control", "_fuelMass", "_engines", "_systems", "_rotors", "_surfaces",
        "_wheels", "_rigidBody", "_effects", "_displays", "_log", "_readout"];
    private _coreSum = 0;
    { _coreSum = _coreSum + _x } forEach _partSums;
    private _perFrameMs = { (_this * 1000 / _frames) toFixed 2 };
    _costItems = [
        _coreSum, _control, _rotors + _surfaces + _wheels + _rigidBody, diag_tickTime - _sinceTick, time - _sinceTime,
        _state, _fuelMass, _engines, _systems, _rotors, _surfaces, _wheels, _rigidBody, _effects, _displays, _log, _readout
    ] apply {_x call _perFrameMs};
    private _packCost  = _heli getVariable "bmkhs_packCost";
    private _packNames = keys _packCost;
    _packNames sort true;
    _costItems pushBack ((_packNames apply {_x + ":" + ((_packCost get _x) call _perFrameMs)}) joinString ";");
};
//What flew it, and on the DLL its call: writing the state, the DLL, reading the answer. They are inside enginesMs
private _coreItems = ["SQF", "", "", ""];
if (_heli getVariable ["bmkhs_coreDll", false]) then {
    _coreItems = ["DLL"] + ((_heli getVariable "bmkhs_dllCost") apply {
        if (_cost isEqualTo []) then { "" } else { (_x * 1000 / ((_cost select 0) max 1)) toFixed 3 }
    });
    _heli setVariable ["bmkhs_dllCost", [0, 0, 0]];
};
_heli setVariable ["bmkhs_frameCost", [0, [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], diag_tickTime, time]];
_heli setVariable ["bmkhs_packCost", createHashMap];
//Targets in ft and kt, like the rest of the log
private _tgtUnits = createHashMapFromArray [["ralt", METERS_TO_FEET], ["alt", METERS_TO_FEET], ["altp", METERS_TO_FEET], ["ias", MPS_TO_KNOTS]];

private _row = [
    time toFixed 2, netId _heli, typeOf _heli,
    (((_heli getVariable "bmkhs_velModelSpace") select 1) * MPS_TO_KNOTS) toFixed 1,
    ((_heli getVariable "bmkhs_gndSpeed") * MPS_TO_KNOTS) toFixed 1,
    (((getPosASL _heli) select 2) * METERS_TO_FEET) toFixed 1,
    ((_heli getVariable "bmkhs_radAlt") * METERS_TO_FEET) toFixed 1,
    //Pressure altitude and FAT as the environment solves them - already ft and deg C
    (_heli getVariable "bmkhs_barAlt") toFixed 1, (_heli getVariable "bmkhs_fat") toFixed 1,
    //The air there: pressure hPa, density kg/m3, dew point deg C, the steady wind, kt and the deg it blows from, and the gust on it, kt east|north|up
    (_heli getVariable "bmkhs_pressure") toFixed 1, (_heli getVariable "bmkhs_rho") toFixed 4,
    (_heli getVariable "bmkhs_dewPoint") toFixed 1,
    ((_heli getVariable "bmkhs_windSpeed") * MPS_TO_KNOTS) toFixed 1, (_heli getVariable "bmkhs_windDirFrom") toFixed 0,
    ((_heli getVariable "bmkhs_velGustWorldSpace") apply {(_x * MPS_TO_KNOTS) toFixed 1}) joinString "|",
    //The rain: its rate, mm/h, and what it has taken off the FAT here, deg C
    bmkhs_envRainRate toFixed 1, (_heli getVariable "bmkhs_rainCooling") toFixed 1,
    ((_heli getVariable "bmkhs_velClimb") * MPS_TO_FPM) toFixed 0,
    _pitch toFixed 2, _bank toFixed 2, (getDir _heli) toFixed 2,
    (_heli getVariable "bmkhs_aero_beta_g") call _f, (_heli getVariable "bmkhs_aero_beta_deg") toFixed 2,
    (deg _wx) toFixed 2, (deg _wy) toFixed 2, (deg _wz) toFixed 2,
    //Angular acceleration this frame, deg/s2 model space x|y|z - against the moments in forces
    ((_heli getVariable "bmkhs_angAccModelSpace") apply {(deg _x) toFixed 1}) joinString "|",
    //Load factor, g along the airframe's up axis
    ((_heli getVariable "bmkhs_loadFactor") select 2) toFixed 2,
    _tq1 call _f, _tq2 call _f, _np1 call _f, _np2 call _f, (_heli getVariable "bmkhs_rtrRpm") call _f,
    (_heli getVariable "bmkhs_cyclicFwdAft") call _f, (_heli getVariable "bmkhs_cyclicLeftRight") call _f,
    (_heli getVariable "bmkhs_pedalLeftRight") call _f, (_heli getVariable "bmkhs_collectiveOutput") call _f,
    (_heli getVariable "bmkhs_forceTrimPosPitch") call _f, (_heli getVariable "bmkhs_forceTrimPosRoll") call _f,
    (_heli getVariable "bmkhs_forceTrimPosYaw") call _f,
    (_heli getVariable ("bmkhs_" + bmkhs_pedalScheme + "PedalLeftOut")) call _f, (_heli getVariable ("bmkhs_" + bmkhs_pedalScheme + "PedalRightOut")) call _f,
    //The control scheme that has each axis: kb / hotasGamepad / mouse - the pedal's, kbGamepad / hotas / mouse
    bmkhs_pitchScheme, bmkhs_rollScheme, bmkhs_pedalScheme
] + _schemeIn + [
    (_heli getVariable "bmkhs_fmcSasPitchOut") call _f, (_heli getVariable "bmkhs_fmcSasRollOut") call _f,
    (_heli getVariable "bmkhs_fmcSasYawOut") call _f,
    (_heli getVariable "bmkhs_fmcAttHoldCycPitchOut") call _f, (_heli getVariable "bmkhs_fmcAttHoldCycRollOut") call _f,
    (_heli getVariable "bmkhs_fmcHdgHoldPedalYawOut") call _f, (_heli getVariable "bmkhs_fmcAltHoldCollOut") call _f,
    (_heli getVariable "bmkhs_mixPitchOut") call _f, (_heli getVariable "bmkhs_mixRollOut") call _f,
    (_heli getVariable "bmkhs_mixYawOut") call _f,
    str ((_heli getVariable "bmkhs_fmcSasAvail") call _b), str ((_heli getVariable "bmkhs_fmcAttHoldAvail") call _b),
    str ((_heli getVariable "bmkhs_fmcAltHoldAvail") call _b), str ((_heli getVariable "bmkhs_fmcHdgHoldAvail") call _b),
    str ((_heli getVariable "bmkhs_fmcFdAvail") call _b),
    str ((_heli getVariable "bmkhs_attHoldActive") call _b), _heli getVariable "bmkhs_attHoldSubMode",
    str ((_heli getVariable "bmkhs_altHoldActive") call _b), _heli getVariable "bmkhs_altHoldSubMode",
    str ((_heli getVariable "bmkhs_hdgHoldActive") call _b), _heli getVariable "bmkhs_hdgHoldSubMode",
    str ((_heli getVariable "bmkhs_forceTrimInterupted") call _b),
    //Auto pedal: on, regime (hdg / ntt / aero), hover heading captured, that heading, the foot's pedal
    str ((bmkhs_autoPedal && {bmkhs_pedalScheme != "hotas"}) call _b), _heli getVariable ["bmkhs_autoPedalRegime", ""],
    str ((_heli getVariable ["bmkhs_autoPedalHdgSet", false]) call _b),
    (_heli getVariable ["bmkhs_autoPedalHdg", 0]) toFixed 1, (_heli getVariable ["bmkhs_autoPedalPos", 0]) call _f,
    //Rate command: on, resting, attitude held (deg), rate asked (deg/s)
    str ((_heli getVariable "bmkhs_rateCommandPitchOn") call _b), str ((_heli getVariable "bmkhs_rateCommandPitchRest") call _b), (_heli getVariable "bmkhs_rateCommandPitchRef") toFixed 2,
    (_heli getVariable "bmkhs_rateCommandPitchRate") toFixed 2,
    str ((_heli getVariable "bmkhs_rateCommandRollOn") call _b), str ((_heli getVariable "bmkhs_rateCommandRollRest") call _b), (_heli getVariable "bmkhs_rateCommandRollRef") toFixed 2,
    (_heli getVariable "bmkhs_rateCommandRollRate") toFixed 2,
    str ((_heli getVariable "bmkhs_rateCommandYawOn") call _b), (_heli getVariable "bmkhs_rateCommandYawRate") toFixed 2,
    //Auto taxi: regime (off / taxi / takeoff / climb), the taxi speed it holds (kt, + forward), its cyclic, its roll cyclic (+ left)
    _heli getVariable "bmkhs_autoTaxiRegime", ((_heli getVariable "bmkhs_autoTaxiSpd") * MPS_TO_KNOTS) toFixed 1,
    (_heli getVariable "bmkhs_autoTaxiOut") call _f, (_heli getVariable "bmkhs_autoTaxiRollOut") call _f,
    //Proportional collective: state, the climb it asks for (fpm), room to the nearest continuous limit (1 clear, 0 on it)
    _heli getVariable "bmkhs_propCollState", ((_heli getVariable "bmkhs_propCollCmd") * MPS_TO_FPM) toFixed 0,
    (_heli getVariable "bmkhs_propCollRoom") call _f,
    ((_fdModes select {_heli getVariable ["bmkhs_fd_" + _x, false]}) joinString "|"),
    (_climb * MPS_TO_FPM) toFixed 0, _wantPitch toFixed 2, _wantBank toFixed 2, _tqRoom call _f,
    str (isEngineOn _heli call _b),
    (_heli getVariable ["bmkhs_engState", []]) joinString "|",
    ((_heli getVariable ["bmkhs_engineOverspeed", []]) apply {_x call _b}) joinString "|",
    ((_heli getVariable ["bmkhs_engTqTimer", []]) apply {_x toFixed 1}) joinString "|",
    //Mass, CoM and boundingCenter, model space m x|y|z - what the rig trims about
    (getMass _heli) toFixed 0,
    ((getCenterOfMass _heli) apply {_x toFixed 3}) joinString "|",
    ((boundingCenter _heli) apply {_x toFixed 3}) joinString "|",
    (_heli getVariable ["bmkhs_stabilatorPosition", 0]) toFixed 2,
    //Core's rigid body is turning the aircraft this frame
    str ((_heli getVariable "bmkhs_rigidBodyActive") call _b),
    //This machine's frame rate, averaged by the engine over its last frames
    diag_fps toFixed 0,
    //The steps Core worked the last frame in, and how long each covered, ms of flight
    str (_heli getVariable "bmkhs_frameSteps"), (_dt * 1000) toFixed 1
] + _costItems + _coreItems + [
    _forces
] + (_fdTargets apply { ((_heli getVariable ["bmkhs_fdTgt_" + _x, 0]) * (_tgtUnits getOrDefault [_x, 1])) toFixed 0 })
  + (_dmgCols apply { ([_heli, _x select 0, _x select 1] call bmkhs_fnc_damageGet) call _f })
  + (_ownDmg apply { (_heli getVariable [_x select 1, 0]) call _f })
  + (_sysVars apply {
        private _v = _heli getVariable [_x, 0];
        if (_v isEqualType true) then { str (_v call _b) } else { if (_v isEqualType 0) then { _v call _f } else { "?" } }
    });

["BMKHSLOG", _row] call _logLines;
