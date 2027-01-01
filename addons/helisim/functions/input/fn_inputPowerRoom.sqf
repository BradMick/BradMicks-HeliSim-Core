/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputPowerRoom

Description:
    How near the engines driving the rotor are to the limit that stops the
    pilot's hands and feet: the proportional collective and auto pedal both
    work inside it. Once a frame, before either.

    A limit that may be exceeded for PROPCOLL_WINDOW_MIN or more does not stop
    them until that time is used; the first that allows less does.

Parameters:
    _heli      - The helicopter [Unit]
    _deltaTime - Frame time, s [Number]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_deltaTime"];
#include "\bmkhs_helisim\functions\core\core.hpp"

private _engState = _heli getVariable "bmkhs_engState";
private _engLever = _heli getVariable "bmkhs_engPowerLeverState";
private _engines  = _heli getVariable "bmkhs_engines";

//Torque the rotors and the drivetrain's own drag ask of the engines, Nm at their shaft
private _demand = 0.0;
{ _demand = _demand + _x } forEach (_heli getVariable "bmkhs_reqEngTorque");
{ _demand = _demand + ((_x get "refTq") * (_heli getVariable "bmkhs_drivetrainDrag")) } forEach _engines;

//What the rotors and the drivetrain ask now over what they asked PROPCOLL_TQ_LAG ago: where the gauge is going
private _lagged = _heli getVariable "bmkhs_propCollTqLagged";
if (_lagged <= 0.0) then { _lagged = _demand };
_lagged = _lagged + (_demand - _lagged) * (1.0 - exp (0.0 - _deltaTime / PROPCOLL_TQ_LAG));
_heli setVariable ["bmkhs_propCollTqLagged", _lagged];
private _ahead = if (_lagged > 0.0) then { _demand / _lagged } else { 1.0 };

//The least room to the limit that stops the lever, on any engine driving the rotor, in bands of it: 1 and over is clear of it, 0 is on it
private _single  = _heli getVariable "bmkhs_isSingleEng";
private _windows = _heli getVariable "bmkhs_propCollWindows";
private _room    = 1.0;
private _easing  = false;
{
    private _index  = _forEachIndex;
    private _engine = _x;
    if ((_engState select _index) == "ON" && {(_engLever select _index) == "FLY"}) then {
        {
            _x params ["_limitKey", "_reading", "_band"];
            private _tiers = _engine get _limitKey;
            if (_tiers isNotEqualTo []) then {
                private _value = (_heli getVariable _reading) select _index;
                private _last  = (count _tiers) - 1;
                private _clock = _windows getOrDefault [format ["%1%2", _reading, _index], [], true];
                while { count _clock <= _last } do { _clock pushBack [0.0, false] };

                //The time used in each tier, and the first tier that stops the lever
                private _stop = -1;
                {
                    _x params ["_limit", "_seconds"];
                    (_clock select _forEachIndex) params ["_used", "_spent"];
                    private _ceiling = if (_forEachIndex == _last) then { 1e10 } else { (_tiers select (_forEachIndex + 1)) select 0 };
                    if (_value > _limit) then {
                        if (_value <= _ceiling) then { _used = (_used + _deltaTime) min _seconds };
                        _spent = _spent || {_used >= (_seconds - PROPCOLL_WINDOW_LEAD)};
                    } else {
                        _used  = (_used - _deltaTime) max 0.0;
                        _spent = _spent && {_used > 0.0};
                    };
                    _clock set [_forEachIndex, [_used, _spent]];
                    if (_stop < 0 && {_spent || {_seconds < PROPCOLL_WINDOW_MIN}}) then { _stop = _forEachIndex };
                } forEach _tiers;
                if (_stop < 0) then { _stop = _last };

                (_tiers select _stop) params ["_line", "_allowed"];
                private _runOut = _allowed >= PROPCOLL_WINDOW_MIN && {(_clock select _stop) select 1};
                if (_runOut || {_stop > 0 && {_allowed <= 0}}) then { _line = _line * (1.0 - PROPCOLL_WINDOW_UNDER) };
                if (_reading == "bmkhs_engPctTq") then { _value = _value * _ahead };
                private _left = (1.0 - (_value / _line)) / _band;
                if (_left < _room) then {
                    _room   = _left;
                    _easing = _runOut;
                };
            };
        } forEach [
             [["tqLimits",  "tqLimitsSe"]  select _single, "bmkhs_engPctTq", PROPCOLL_TQ_BAND]
            ,[["tgtLimits", "tgtLimitsSe"] select _single, "bmkhs_engTgt",   PROPCOLL_TGT_BAND]
            ,["ngLimits",                                  "bmkhs_engPctNg", PROPCOLL_NG_BAND]
        ];
    };
} forEach _engines;

_heli setVariable ["bmkhs_propCollRoom",   _room];
_heli setVariable ["bmkhs_propCollEasing", _easing];
