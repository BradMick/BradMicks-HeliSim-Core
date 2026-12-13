/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_rigidBodyContact

Description:
    One Arma contact (EpeContactStart). It hands the aircraft to Arma's physics
    for RIGID_BODY_CONTACT_TIME, unless it is with what one of Core's wheels on
    the ground stands on - the terrain, a roof, a deck: that is the model's own
    wheels, which Core's wheels carry. Touches with anything else hand it over.

Parameters:
    _heli  - The helicopter [Object]
    _other - What it touched, null for the terrain [Object]
    _pos   - The contact point, world [Array]

Returns:
    Nothing

Author:
    BradMick
---------------------------------------------------------------------------- */
params ["_heli", "_other", "_pos"];

//What Core's wheels on the ground stand on, each [object, its parent] - objNull for the terrain
private _compression = _heli getVariable ["bmkhs_wheelCompression", []];
private _grounds     = _heli getVariable ["bmkhs_wheelGround", []];
private _under       = [];
{ if (_x >= 0.0) then { _under pushBack (_grounds select _forEachIndex) } } forEach _compression;

//The model's own wheels, carried by Core's: a touch with what one of them stands on
private _ignored = (_under findIf {
    _x params ["_object", "_parent"];
    if (isNull _other) then { isNull _object } else { _other == _object || {_other == _parent} }
}) >= 0;

if (!_ignored) then { _heli setVariable ["bmkhs_rigidBodyContactTime", CBA_missionTime] };

//One RPT line a touch with Core's flight log: the point in the model frame, and what the wheels on the ground stand on
if (bmkhs_flightLog) then {
    diag_log format ["CONTACT,%1,%2,%3,%4,%5", time toFixed 2, ["arma", "ignored"] select _ignored, _other,
        ((_heli vectorWorldToModel (_pos vectorDiff (getPosWorld _heli))) apply { _x toFixed 3 }) joinString "|",
        (_under apply { str (_x select 0) }) joinString "|"];
};
