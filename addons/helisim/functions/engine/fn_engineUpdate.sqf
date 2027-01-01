/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_engineUpdate

Description:
    Monitors and controls engine states.

Parameters:
    _heli      - The helicopter to get information from [Unit].

Returns:
    ...

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli"];
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\systems\systems.hpp"
#include "\bmkhs_helisim\functions\engine\engine.hpp"

//Starts run off bleed air, whatever is supplying it. True by default so an airframe that
//models no pneumatics starts as before.
private _pneuAvail = _heli getVariable ["bmkhs_pneuAvail", true];

private _engState       = _heli getVariable "bmkhs_engState";
private _engPwrLvrState = _heli getVariable "bmkhs_engPowerLeverState";
private _allOff         = (_engState findIf {_x != "OFF"}) < 0;
private _rtrRPM         = _heli getVariable "bmkhs_rtrRpm";

private _shiftLocked = _heli getVariable "bmkhs_shiftLocked";
private _useSystems  = _heli getVariable ["bmkhs_useSystems", false];
//private _isAutorotating  = _heli getVariable "bmkhs_isAutorotating";


if (local _heli) then {
    //The lock off the main rotor's hitpoint, and the damage it had back on it
    private _unlockRotor = {
        if (_heli getVariable "bmkhs_shiftLocked") then {
            _heli setVariable ["bmkhs_shiftLocked", false];
            [_heli, "mainRotor", _heli getVariable "bmkhs_rtrLockDmg"] call bmkhs_fnc_damageSet;
        };
    };

    /*
    if (([_heli, "mainRotor"] call bmkhs_fnc_damageGet) < 1.0) then {
        private _lastRtdUpdate = _heli getVariable ["bmkhs_lastUpdate", 0];
        if (cba_missionTime > _lastRtdUpdate + MIN_TIME_BETWEEN_UPDATES) then {
            private _realRPM = (_heli animationPhase "mainRotorRPM") * 1.08 / 10;
            if (_realRPM > _rtrRPM && _rtrRPM < 0.9) then {
                [_heli, "mainRotor", 0.9] call bmkhs_fnc_damageSet;
            } else {
                [_heli, "mainRotor", 0.0] call bmkhs_fnc_damageSet;
                _heli engineOn true;
            };
            _heli setVariable ["bmkhs_lastUpdate", cba_missionTime];
        };
    } else {
        _heli engineOn false;
    };

    if (_allOff && _rtrRPM < 0.5) then {
        _heli engineOn false;
        [_heli, "mainRotor", 0.9] call bmkhs_fnc_damageSet;
    };
    */
    //The aircraft's first frame. An engine already on was placed running - a mission's flying start,
    //a sim's hot start - and starts running, not from rest.
    private _placedRunning = false;
    private _kept = false;
    if (_heli getVariable "bmkhs_engFirstFrame") then {
        [_heli, "bmkhs_engFirstFrame", false] call bmkhs_fnc_utilUpdateNetworkGlobal;
        _placedRunning = isEngineOn _heli;
        //On the ground only Hot Start starts it running, whatever Arma has its engine at
        if (_placedRunning && {isTouchingGround _heli || {((getPos _heli) select 2) < 0.15}}) then {
            _heli engineOn false;
            _placedRunning = false;
            _kept = true;
        };
    };
    //Hot Start, ticked in the editor: with a player aboard (bmkhs_fnc_coreUpdate), it starts as one placed running. Used once.
    private _ticked = _heli getVariable ["bmkhs_hotStart", false];
    if (_ticked) then {
        _heli setVariable ["bmkhs_hotStart", false, true];
        if (_allOff) then {
            _heli engineOn true;
            _placedRunning = true;
        };
    };
    if (_placedRunning) then { [_heli, _ticked] call bmkhs_fnc_engineSayRunning };

    if (_useSystems) then {
        if (_placedRunning) then {
            [_heli] call bmkhs_fnc_engineSeedRunning;
            //Read again: everything below decides on them, and they were cold
            _engState       = _heli getVariable "bmkhs_engState";
            _engPwrLvrState = _heli getVariable "bmkhs_engPowerLeverState";
            _allOff         = (_engState findIf {_x != "OFF"}) < 0;
            _rtrRPM         = _heli getVariable "bmkhs_rtrRpm";
        };
        //The cockpit switches are LEVELS the engine reads, not commands pushed at it. A
        //start switch held at Start (+1) begins the sequence; ignition override (-1) aborts
        //it. The power lever's own value is what the throttle follows, and FLY against a set
        //rotor brake is refused here - the switch moves, the engine declines to drive it.
        private _brakeOn = (_heli getVariable ["bmkhs_rotorBrakeVal", 0]) > 0;
        private _failed  = _heli getVariable "bmkhs_engFailed";
        {
            private _e   = _forEachIndex;
            private _st  = _x;
            private _sw  = _heli getVariable [format ["bmkhs_eng%1StartSwVal", _e + 1], 0];
            private _lvr = _heli getVariable [format ["bmkhs_eng%1PwrLvrVal",  _e + 1], 0];

            if (_sw > 0 && {_st == "OFF"} && {!(_failed select _e)}) then {
                [_heli, "bmkhs_engState", _e, "STARTING", true] call bmkhs_fnc_utilSetArrayVariable;
                //A start begun with the brake set latches its caution off until the brake
                //comes off - a locked-rotor start is deliberate the whole way through.
                if (_brakeOn) then {
                    [_heli, "bmkhs_rtrBrkStartLatch", 1] call bmkhs_fnc_utilUpdateNetworkGlobal;
                };
            };
            if (_sw < 0 && {_st == "STARTING"}) then {
                [_heli, "bmkhs_engState", _e, "OFF", true] call bmkhs_fnc_utilSetArrayVariable;
            };

            private _want = switch (true) do {
                case (_lvr >= 1.0): {"FLY"};
                case (_lvr > 0.0):  {"IDLE"};
                default             {"OFF"};
            };
            if (_want != (_engPwrLvrState select _e)) then {
                [_heli, "bmkhs_engPowerLeverState", _e, _want, true] call bmkhs_fnc_utilSetArrayVariable;
                if (_want == "OFF" && {_st == "ON"}) then {
                    [_heli, "bmkhs_engState", _e, "OFF", true] call bmkhs_fnc_utilSetArrayVariable;
                };
            };
        } forEach _engState;

        //A running engine is a bleed air source. The aircraft gates its bleed component on
        //this; whether that matters is the airframe's business, not the engine's.
        [_heli, "bmkhs_engBleedAvail", "FLY" in (_heli getVariable "bmkhs_engPowerLeverState")]
            call bmkhs_fnc_utilUpdateNetworkGlobal;

        //With a start procedure, the engine runs when the procedure says so. Holding the
        //rotor off until then is what stops the player spinning it up with the throttle.
        if (([_heli, "mainRotor"] call bmkhs_fnc_damageGet) > 0.9) then {
            _heli engineOn false;
        } else {
            if (!_allOff || _rtrRPM >= 0.5) then {
                _heli engineOn true;
            } else {
                _heli engineOn false;
            };
        };
        if (_allOff && _rtrRPM < 0.1) then { //prevents player holding shift causing Rotor spinning
            _heli engineOn false;
            private _rtrDmg = [_heli, "mainRotor"] call bmkhs_fnc_damageGet;
            if (_rtrDmg >= 1.0) then {
                //Destroyed: it cannot turn, and stays so until it is repaired
                _heli setVariable ["bmkhs_shiftLocked", false];
            } else {
                //Its own damage is kept while the lock has the hitpoint. Off 0.9 with the lock on, it has been hit or repaired
                private _off = _rtrDmg - 0.9;
                if (!_shiftLocked || {_off < -SYS_RTR_LOCK_TOL}) then {
                    _heli setVariable ["bmkhs_rtrLockDmg", _rtrDmg];
                } else {
                    if (_off > SYS_RTR_LOCK_TOL) then { _heli setVariable ["bmkhs_rtrLockDmg", ((_heli getVariable "bmkhs_rtrLockDmg") + _off) min 1.0] };
                };
                if ((_heli getVariable "bmkhs_rtrLockDmg") >= 1.0) then {
                    _heli setVariable ["bmkhs_shiftLocked", false];
                    [_heli, "mainRotor", 1.0] call bmkhs_fnc_damageSet;
                } else {
                    _heli setVariable ["bmkhs_shiftLocked", true];
                    [_heli, "mainRotor", 0.9] call bmkhs_fnc_damageSet;
                };
            };
        } else {
            call _unlockRotor;
        };
    } else {
        //No start procedure to wait for, so Arma's own start is the signal - the player
        //moves the throttle, the aircraft wakes up, and the engine state follows rather
        //than holding it off forever.
        //STARTING, not ON - the engine model spools Ng from there and flips itself to ON
        //at running speed. Setting ON directly skips the spool, which surges the rotor and
        //trips the engine-out warning against an Ng still climbing from zero.
        //Everything wakes together: buses, pressure and the engines. Nothing is simulated
        //without systems, so these are set once here rather than solved.
        //Arma stops the engine when someone gets out - that one is ignored. Added on whichever
        //machine owns the aircraft, so it is there wherever this runs.
        if (isNil {_heli getVariable "bmkhs_getOutEH"}) then {
            _heli setVariable ["bmkhs_getOutEH", _heli addEventHandler ["GetOut", {
                (_this select 0) setVariable ["bmkhs_getOutFrame", diag_frameNo];
            }]];
        };
        private _awake   = _placedRunning || {!_kept && {isEngineOn _heli}};
        private _justOut = (diag_frameNo - (_heli getVariable ["bmkhs_getOutFrame", -10])) <= 1;
        //An empty aircraft runs on too. Engine off from anyone aboard is respected.
        if (!_awake && {_justOut || {((crew _heli) findIf {alive _x}) < 0}} && {(_engState findIf {_x != "OFF"}) >= 0}) then {
            _heli engineOn true;
            _awake = true;
        };
        if ((_heli getVariable ["bmkhs_acBusOn", false]) isNotEqualTo _awake) then {
            [_heli, "bmkhs_acBusOn",    _awake] call bmkhs_fnc_utilUpdateNetworkGlobal;
            [_heli, "bmkhs_dcBusOn",    _awake] call bmkhs_fnc_utilUpdateNetworkGlobal;
            [_heli, "bmkhs_battBusOn",  _awake] call bmkhs_fnc_utilUpdateNetworkGlobal;
            [_heli, "bmkhs_priHydPsi",  [0.0, 3000.0] select _awake] call bmkhs_fnc_utilUpdateNetworkGlobal;
            [_heli, "bmkhs_utilHydPsi", [0.0, 3000.0] select _awake] call bmkhs_fnc_utilUpdateNetworkGlobal;
        };

        if (_awake) then {
            if (_placedRunning) then {
                [_heli] call bmkhs_fnc_engineSeedRunning;
            } else {
                //Through the control so the lever animates over its normal travel - setting the
                //state directly snaps it, and the rotor surges with it.
                private _failed = _heli getVariable "bmkhs_engFailed";
                {
                    if (_x == "OFF" && {!(_failed select _forEachIndex)}) then {
                        [_heli, "bmkhs_engState", _forEachIndex, "STARTING", true] call bmkhs_fnc_utilSetArrayVariable;
                        [_heli, "bmkhs_engPowerLeverState", _forEachIndex, "IDLE", true] call bmkhs_fnc_utilSetArrayVariable;
                        [format ["eng%1PwrLvr", _forEachIndex + 1], 1, _heli] call bmkhs_fnc_controlSet;
                    };
                } forEach _engState;

                //Started at IDLE; to FLY once Ng has held at idle.
                {
                    private _e = _forEachIndex;
                    if ((_engState select _e) == "ON" && {(_engPwrLvrState select _e) == "IDLE"}) then {
                        private _since = _heli getVariable "bmkhs_engIdleSince" select _e;
                        if ((_heli getVariable "bmkhs_engPctNg" select _e) < (GT_IDLE_STABLE_FRAC * (_x get "idleNg"))) then {
                            _since = -1;
                        } else {
                            //The mission clock, not time - this travels in the packed state, so the
                            //next owner reads it against its own clock.
                            if (_since < 0) then { _since = CBA_missionTime };
                            if (CBA_missionTime >= _since + GT_IDLE_TO_FLY_SEC) then {
                                [_heli, "bmkhs_engPowerLeverState", _e, "FLY", true] call bmkhs_fnc_utilSetArrayVariable;
                                [format ["eng%1PwrLvr", _e + 1], 2, _heli] call bmkhs_fnc_controlSet;
                                _since = -1;
                            };
                        };
                        [_heli, "bmkhs_engIdleSince", _e, _since] call bmkhs_fnc_utilSetArrayVariable;
                    };
                } forEach (_heli getVariable "bmkhs_engines");
            };
        } else {
            //Engine off - the levers to OFF too, or the engine model keeps making power from them
            {
                if (_x != "OFF") then {
                    [_heli, "bmkhs_engState", _forEachIndex, "OFF", true] call bmkhs_fnc_utilSetArrayVariable;
                };
                if ((_engPwrLvrState select _forEachIndex) != "OFF") then {
                    [_heli, "bmkhs_engPowerLeverState", _forEachIndex, "OFF", true] call bmkhs_fnc_utilSetArrayVariable;
                    [format ["eng%1PwrLvr", _forEachIndex + 1], 0, _heli] call bmkhs_fnc_controlSet;
                };
            } forEach _engState;
        };
        call _unlockRotor;
    };
};


if !_pneuAvail then {
    {
        if (_x == "STARTING") then {
            [_heli, "bmkhs_engState", _forEachIndex, "OFF", true] call bmkhs_fnc_utilSetArrayVariable;
        };
    } forEach _engState;
};

[_heli, _heli getVariable "bmkhs_deltaTime"] call bmkhs_fnc_engineFuelAvail;

if (currentPilot _heli == player || local _heli) then {
    //Config names the assembly, so a new engine type is a folder and a config string.
    {
        private _fnc = missionNamespace getVariable [format ["bmkhs_fnc_%1", _x get "engineType"], {}];
        [_heli, _forEachIndex, _x] call _fnc;
    } forEach (_heli getVariable "bmkhs_engines");
};

if (local _heli) then {
    [_heli, _heli getVariable "bmkhs_deltaTime"] call bmkhs_fnc_engineDamage;
};

private _engFailed = _heli getVariable "bmkhs_engFailed";
private _fuelAvail = _heli getVariable "bmkhs_engFuelAvail";
private _overspeed = _heli getVariable "bmkhs_engineOverspeed";

{
    if (_x || {_overspeed select _forEachIndex} || {!(_fuelAvail select _forEachIndex)}) then {
        [_heli, "bmkhs_engState", _forEachIndex, "OFF", true] call bmkhs_fnc_utilSetArrayVariable;
    };
} forEach _engFailed;

//Oil pressure low - running or failed, the lever out of OFF, below the minimum. Latched until a repair.
if (local _heli) then {
    private _state = _heli getVariable "bmkhs_engState";
    private _lever = _heli getVariable "bmkhs_engPowerLeverState";
    private _oil   = _heli getVariable "bmkhs_engOilPsi";
    private _low   = _heli getVariable "bmkhs_engOilPsiLow";
    {
        private _isLow = ((_state select _forEachIndex) == "ON" || {_engFailed select _forEachIndex})
            && {(_lever select _forEachIndex) != "OFF"}
            && {(_oil select _forEachIndex) < ((_x get "oilPsiLimits") select 0)};
        if (_isLow && {!(_low select _forEachIndex)}) then {
            [_heli, "bmkhs_engOilPsiLow", _forEachIndex, true, true] call bmkhs_fnc_utilSetArrayVariable;
        };
    } forEach (_heli getVariable "bmkhs_engines");
};
