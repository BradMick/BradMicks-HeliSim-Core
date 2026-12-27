/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputProportionalCollective

Description:
    The keyboard's proportional collective: a held key asks for a climb or a
    descent of PROPCOLL_CLIMB and the lever is moved to give it, inside the
    engines' continuous limits. Released, the aircraft levels off - slow, it
    holds its height; fast, the lever stays where it is.

    bmkhs_propCollState:
        off       not in use
        standby   the altitude hold has the collective
        ground    on the ground: the keys move the lever
        climb     up held
        descend   down held
        level     released, easing the climb to nothing
        hold      slow and level: the height captured is held
        cruise    fast and level: the lever stays, but for the lift a bank costs
        lowering  no engine drives the rotor: the lever is going to the bottom
        direct    it is there: the keys move the lever

    The climb loop works in vertical acceleration, over what the main rotors'
    lift tables give for the lever at this weight, speed, rpm and air.

Parameters:
    _heli      - The helicopter [Unit]
    _deltaTime - Frame time, s [Number]

Returns:
    The lever, 0..1 [Number]

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_deltaTime"];
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"

private _key       = _heli getVariable "bmkhs_inputCollectiveKey";
private _climb     = _heli getVariable "bmkhs_velClimb";
private _gndSpeed  = _heli getVariable "bmkhs_gndSpeed";
private _onGround  = [_heli] call bmkhs_fnc_stateOnGround;
private _heightAgl = (ASLToAGL getPosASL _heli) select 2;

private _was       = _heli getVariable "bmkhs_propCollState";
private _lever     = _heli getVariable "bmkhs_propCollLever";
private _climbPrev = _heli getVariable "bmkhs_propCollClimbPrev";
//Taking the lever, it starts from where it is. Its own, not collectiveOutput, which the mechanical lag trails.
if (_was in ["off", "standby"]) then {
    _lever     = _heli getVariable "bmkhs_collectiveOutput";
    _climbPrev = _climb;
};

//Under this speed the height is held
private _slow = _gndSpeed < (KNOTS_TO_MPS * ([PROPCOLL_HOLD_IN_KTS, PROPCOLL_HOLD_OUT_KTS] select (_heli getVariable "bmkhs_propCollSlow")));
_heli setVariable ["bmkhs_propCollSlow", _slow];

//An engine on, its lever at FLY, is one driving the rotor
private _engState = _heli getVariable "bmkhs_engState";
private _engLever = _heli getVariable "bmkhs_engPowerLeverState";
private _engines  = _heli getVariable "bmkhs_engines";
private _driving  = [];
{
    if ((_engState select _forEachIndex) == "ON" && {(_engLever select _forEachIndex) == "FLY"}) then { _driving pushBack _forEachIndex };
} forEach _engines;

/////////////////////////////////////////////////////////////////////////////////////////////
// State                /////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
private _state = switch (true) do {
    case (_onGround):                                                  { "ground" };
    case (_driving isEqualTo [] && {_was == "direct"}):                { "direct" };
    case (_driving isEqualTo []):                                      { ["lowering", "direct"] select (_lever <= 0.0) };
    case (_key > 0):                                                   { "climb" };
    case (_key < 0):                                                   { "descend" };
    case (_heli getVariable "bmkhs_altHoldActive"):                    { "standby" };
    case (_was == "hold"   && {_slow}):                                { "hold" };
    case (_was == "hold"):                                             { "cruise" };
    case (_was == "cruise" && {!_slow}):                               { "cruise" };
    default                                                            { "level" };
};

private _cmd = _heli getVariable "bmkhs_propCollCmd";
//The climb asked for starts at the climb there is
if !(_was in ["climb", "descend", "level", "hold"]) then { _cmd = _climb };
if (_state != _was) then {
    //Where the lever was when the key went down: up never takes it lower, down never higher
    if (_state in ["climb", "descend"]) then { _heli setVariable ["bmkhs_propCollPress", _lever] };
    if (_state == "level") then { _heli setVariable ["bmkhs_propCollLevelTime", 0.0] };
};

//Level: slow, the height is captured where the climb stops; fast, the lever stays there
if (_state == "level") then {
    private _levelTime = (_heli getVariable "bmkhs_propCollLevelTime") + _deltaTime;
    _heli setVariable ["bmkhs_propCollLevelTime", _levelTime];
    private _settled = _cmd == 0.0 && {abs _climb < PROPCOLL_LEVEL_CLIMB};
    if (_slow) then {
        if (_settled) then {
            _state = "hold";
            _heli setVariable ["bmkhs_propCollHeight", _heightAgl];
        };
    } else {
        if (_settled || {_levelTime > PROPCOLL_LEVEL_TIME}) then { _state = "cruise" };
    };
};

/////////////////////////////////////////////////////////////////////////////////////////////
// Vertical acceleration for the lever, m/s2 per unit   /////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
private _vel   = _heli getVariable "bmkhs_velModelSpace";
private _velXY = (vectorMagnitude [_vel select 0, _vel select 1, 0.0]) min VEL_VNE;
private _coll  = ((_heli getVariable "bmkhs_fltCtrlCollOut") max 0.0) min 1.0;
private _low   = (_coll - PROPCOLL_SLOPE_STEP) max 0.0;
private _high  = (_coll + PROPCOLL_SLOPE_STEP) min 1.0;
private _lift  = 0.0;
{
    if ((_x get "type") == MAIN) then {
        private _map      = _x get "controlMap";
        private _table    = _x get "liftCoefTable";
        private _liftCoef = {
            private _tableKey = if (_map isEqualTo []) then { _this } else { ([_map, _this] call bmkhs_fnc_mathLinearInterp) select 1 };
            [_table, _tableKey, _velXY] call bmkhs_fnc_mathLinearInterp2D
        };
        private _bladeVel = (2.0 * pi) * (((_heli getVariable "bmkhs_xmsnOutputRpm") / (_x get "gearRatio")) / 60.0) * (_x get "bladeRadius") * 0.75;
        private _bladeDyn = 0.5 * (_heli getVariable "bmkhs_rho") * (_x get "bladeRadius") * (_x get "bladeChord") * (_bladeVel * _bladeVel);
        _lift = _lift + ((_x get "numBlades") * _bladeDyn * (((_high call _liftCoef) - (_low call _liftCoef)) / (_high - _low)));
    };
} forEach (_heli getVariable "bmkhs_simpleRotors");
private _accPerLever = (_lift / ((_heli getVariable "bmkhs_gwt") max 1.0)) max PROPCOLL_ACC_MIN;

/////////////////////////////////////////////////////////////////////////////////////////////
// Continuous limits    /////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The least room to a first book limit on any engine driving the rotor, in bands of it: 1 and over is clear of it, 0 is on it
private _single = _heli getVariable "bmkhs_isSingleEng";
private _room   = 1.0;
{
    private _index  = _x;
    private _engine = _engines select _index;
    {
        _x params ["_limitKey", "_reading", "_band"];
        private _tiers = _engine get _limitKey;
        if (_tiers isNotEqualTo []) then {
            private _limit = (_tiers select 0) select 0;
            _room = _room min ((1.0 - (((_heli getVariable _reading) select _index) / _limit)) / _band);
        };
    } forEach [
         [["tqLimits",  "tqLimitsSe"]  select _single, "bmkhs_engPctTq", PROPCOLL_TQ_BAND]
        ,[["tgtLimits", "tgtLimitsSe"] select _single, "bmkhs_engTgt",   PROPCOLL_TGT_BAND]
        ,["ngLimits",                                  "bmkhs_engPctNg", PROPCOLL_NG_BAND]
    ];
} forEach _driving;

/////////////////////////////////////////////////////////////////////////////////////////////
// The lever            /////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
private _step = 0.0;
private _bank = _heli getVariable "bmkhs_propCollBank";

//The climb asked for, eased onto, and the lever that gives it
if (_state in ["climb", "descend", "level", "hold"]) then {
    private _want = switch (_state) do {
        case "climb":   { PROPCOLL_CLIMB };
        case "descend": { 0.0 - PROPCOLL_CLIMB };
        case "hold":    { ((((_heli getVariable "bmkhs_propCollHeight") - _heightAgl) * PROPCOLL_HOLD_GAIN) max (0.0 - PROPCOLL_CLIMB)) min PROPCOLL_CLIMB };
        default         { 0.0 };
    };
    private _cmdPrev = _cmd;
    private _cmdStep = PROPCOLL_CLIMB_ACC * _deltaTime;
    _cmd  = _cmd + (((_want - _cmd) max (0.0 - _cmdStep)) min _cmdStep);
    _step = ((PROPCOLL_KI * (_cmd - _climb) * _deltaTime) + (PROPCOLL_KP * ((_cmd - _cmdPrev) - (_climb - _climbPrev)))) / _accPerLever;

    private _toPress = (_heli getVariable "bmkhs_propCollPress") - _lever;
    if (_state == "climb"   && {_step < 0.0}) then { _step = _step max (_toPress min 0.0) };
    if (_state == "descend" && {_step > 0.0}) then { _step = _step min (_toPress max 0.0) };
    private _stepMax = PROPCOLL_RATE_MAX * _deltaTime;
    _step = (_step max (0.0 - _stepMax)) min _stepMax;
};

//The keys move the lever
if (_state in ["ground", "direct"]) then { _step = _key * PROPCOLL_KEY_RATE * _deltaTime };

//The lift the bank costs, up to standard rate's
if (_state == "cruise") then {
    private _bankNow  = abs ((_heli call BIS_fnc_getPitchBank) select 1);
    private _standard = atan ((((_vel select 1) max 0.0) * (rad PROPCOLL_TURN_RATE)) / GRAVITY);
    private _bankLift = (GRAVITY * ((1.0 / (cos (_bankNow min _standard))) - 1.0)) / _accPerLever;
    //Leveled in a bank, the lever has it already
    if (_was != "cruise") then { _bank = _bankLift };
    private _stepMax  = PROPCOLL_RATE_MAX * _deltaTime;
    _step = ((_bankLift - _bank) max (0.0 - _stepMax)) min _stepMax;
};

//Inside a band of a limit the lever rises slower, not at all on it, and comes down over it
if (_driving isNotEqualTo [] && {_state != "standby"} && {_room < 1.0}) then {
    _step = _step min (((_room * PROPCOLL_LIMIT_RATE) max (0.0 - PROPCOLL_KEY_RATE)) * _deltaTime);
};

//No engine: down fast, easing onto the bottom
if (_state == "lowering") then {
    _step = 0.0 - ((((_lever * PROPCOLL_DROP_PER) max PROPCOLL_DROP_MIN) min PROPCOLL_DROP_MAX) * _deltaTime);
};

private _leverNew = ((_lever + _step) max 0.0) min 1.0;
//What the lever holds for the bank, taken back off as it rolls out
_bank = if (_state == "cruise") then { (_bank + (_leverNew - _lever)) max 0.0 } else { 0.0 };

_heli setVariable ["bmkhs_propCollState",     _state];
_heli setVariable ["bmkhs_propCollLever",     _leverNew];
_heli setVariable ["bmkhs_propCollCmd",       _cmd];
_heli setVariable ["bmkhs_propCollClimbPrev", _climb];
_heli setVariable ["bmkhs_propCollBank",      _bank];
_heli setVariable ["bmkhs_propCollRoom",      _room];

_leverNew
