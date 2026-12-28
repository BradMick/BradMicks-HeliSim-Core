/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rigidBodyMoved

Description:
    Zeus moved or turned the aircraft: Core goes on from where it was put. At the
    speed it had, or stopped if that was under RIGID_BODY_MOVED_SPEED. One held on
    its wheels is let go, to settle where it is.

    Runs on the machine that owns the aircraft, from the CuratorObjectEdited
    handler (fn_eventPreInit), which runs on the Zeus's. Core writes the aircraft's
    position every frame, so a mission script that moves one calls this too.

Parameters:
    _heli - The helicopter [Object]
    _pos  - Where it was put, getPosWorld [Array]
    _dir  - Its vectorDir there [Array]
    _up   - Its vectorUp there [Array]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"

params ["_heli", "_pos", "_dir", "_up"];

if (!local _heli || {!(_heli getVariable ["bmkhs_initialised", false])}) exitWith {};

_heli setVectorDirAndUp [_dir, _up];
_heli setPosWorld _pos;

//An empty one waiting in the air waits again, from here (bmkhs_fnc_corePlaceEmpty)
private _waiting = _heli getVariable "bmkhs_placeEmptyHeld";
if (!(_heli getVariable "bmkhs_placeEmptyDone") && {_waiting isNotEqualTo []}) exitWith {
    _heli setVariable ["bmkhs_placeEmptyHeld", [CBA_missionTime, _pos, _dir, _up, _waiting select 4]];
};

private _flying = _heli getVariable "bmkhs_rigidBodyActive";
if (CBA_missionTime - (_heli getVariable "bmkhs_rigidBodyMovedLogged") >= 1.0) then {
    _heli setVariable ["bmkhs_rigidBodyMovedLogged", CBA_missionTime];
    diag_log text format ["[BMKHS] MOVED: Zeus put the aircraft at %1, %2", _pos apply {_x toFixed 1},
        if (_flying) then { format ["%1 m from where Core had it", (_pos vectorDistance (_heli getVariable "bmkhs_rigidBodyPos")) toFixed 1] } else { "held on its wheels or Arma's" }];
};

//The wheels and the DLL read this one on their next frame
_heli setVariable ["bmkhs_rigidBodyMoved", true];
_heli setVariable ["bmkhs_rigidBodyPos",   _pos];
_heli setVariable ["bmkhs_rigidBodyDir",   _dir];
_heli setVariable ["bmkhs_rigidBodyUp",    _up];
if (_flying && {vectorMagnitude (_heli getVariable "bmkhs_rigidBodyVel") < RIGID_BODY_MOVED_SPEED}) then {
    _heli setVariable ["bmkhs_rigidBodyVel",    [0.0, 0.0, 0.0]];
    _heli setVariable ["bmkhs_rigidBodyAngVel", [0.0, 0.0, 0.0]];
};
