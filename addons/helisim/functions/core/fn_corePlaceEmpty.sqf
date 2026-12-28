/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_corePlaceEmpty

Description:
    An aircraft spawned in the air with nobody aboard goes on the ground, cold.
    Once, when it spawns: one that empties later is left alone, and so is one
    being carried or slung.

    It is held where it spawned for PLACE_EMPTY_WAIT first, because a mission
    script may create the aircraft and then put the crew in. A crew that boards
    in that time has it as it was spawned.

    The ground is the first surface under it: a roof, a deck or the terrain.
    Over open water there is none, and it falls. An aircraft with wheels is
    then sat on them by bmkhs_fnc_suspensionPlace.

Parameters:
    _heli - The helicopter [Object]

Returns:
    It is being held this frame [Bool]

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"

params ["_heli"];

if (_heli getVariable "bmkhs_placeEmptyDone") exitWith { false };

private _held = _heli getVariable "bmkhs_placeEmptyHeld";

//Nothing to do: crewed, carried, slung, or already on the ground
if (((crew _heli) findIf {alive _x}) >= 0
    || {!isNull attachedTo _heli}
    || {!isNull isVehicleCargo _heli}
    || {!isNull ropeAttachedTo _heli}
    || {(getPos _heli select 2) <= PLACE_EMPTY_HEIGHT}) exitWith {
    _heli setVariable ["bmkhs_placeEmptyDone", true, true];
    if (_held isNotEqualTo []) then { _heli setVelocity (_held select 4) };
    false
};

if (_held isEqualTo []) then {
    _held = [CBA_missionTime, getPosWorld _heli, vectorDir _heli, vectorUp _heli, velocity _heli];
    _heli setVariable ["bmkhs_placeEmptyHeld", _held];
};
//Put somewhere else while it waits - by Zeus or a script: it waits there, from now
if ((getPosWorld _heli) vectorDistance (_held select 1) > PLACE_EMPTY_HEIGHT || {(vectorDir _heli) vectorDotProduct (_held select 2) < 0.999}) then {
    _held = [CBA_missionTime, getPosWorld _heli, vectorDir _heli, vectorUp _heli, _held select 4];
    _heli setVariable ["bmkhs_placeEmptyHeld", _held];
};
_held params ["_since", "_pos", "_dir", "_up", "_vel"];

if (CBA_missionTime < _since + PLACE_EMPTY_WAIT) exitWith {
    _heli setPosWorld _pos;
    _heli setVectorDirAndUp [_dir, _up];
    _heli setVelocity [0.0, 0.0, 0.0];
    _heli setAngularVelocity [0.0, 0.0, 0.0];
    true
};

_heli setVariable ["bmkhs_placeEmptyDone", true, true];

//The first surface under it, or the terrain when nothing is in range
private _hits   = lineIntersectsSurfaces [_pos, _pos vectorAdd [0.0, 0.0, -PLACE_EMPTY_RANGE], _heli, objNull, true, 1, "GEOM"];
private _ground = [_pos select 0, _pos select 1, getTerrainHeightASL _pos];
private _normal = surfaceNormal _pos;
if (_hits isNotEqualTo []) then {
    _ground = _hits select 0 select 0;
    _normal = _hits select 0 select 1;
};

//Open water: that was the sea bed
if ((_ground select 2) < 0.0 && {surfaceIsWater _pos}) exitWith {
    _heli setVelocity _vel;
    false
};

//Standing on the surface, its heading kept
private _right = vectorNormalized ([_dir select 0, _dir select 1, 0.0] vectorCrossProduct _normal);
_heli engineOn false;
_heli setVectorDirAndUp [_normal vectorCrossProduct _right, _normal];
_heli setPosASL _ground;
_heli setVelocity [0.0, 0.0, 0.0];
_heli setAngularVelocity [0.0, 0.0, 0.0];

false
