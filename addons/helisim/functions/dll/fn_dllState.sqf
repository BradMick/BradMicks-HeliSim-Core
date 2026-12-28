/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_dllState

Description:
    A frame's state of the aircraft and the mission for Core's DLL, in the order its
    armaState reads it. A position goes as its whole meters and the rest apart:
    a number is sent with six figures, too few for a map's.

Parameters:
    _heli    - The helicopter [Object]
    _awake   - Its engine is on [Boolean]
    _placed  - It was placed running, this frame [Boolean]
    _piloted - This machine's player flies it (bmkhs_fnc_inputRead) [Boolean]
    _sat     - It was sat on its wheels, this frame (bmkhs_fnc_suspensionPlace) [Boolean]
    _ground  - Under each wheel, [there is a surface, its height ASL] [Array]

Returns:
    The state [Array]
---------------------------------------------------------------------------- */
params ["_heli", "_awake", "_placed", "_piloted", ["_sat", false], ["_ground", []]];

private _pos    = getPosWorld _heli;
private _whole  = _pos apply { floor _x };

[
    CBA_missionTime, dayTime, overcast, rain, fog, gusts, wind,
    _whole, _pos vectorDiff _whole, (getPosASL _heli) vectorDiff _pos,
    velocity _heli, vectorDir _heli, vectorUp _heli, angularVelocityModelSpace _heli,
    (getPos _heli) select 2, getTerrainHeightASL _pos,
    getCenterOfMass _heli, getMass _heli, fuel _heli,
    isTouchingGround _heli,
    CBA_missionTime - (_heli getVariable "bmkhs_rigidBodyContactTime"),
    //Not the frame after the DLL's last: it takes the aircraft again from where it is
    diag_frameNo - (_heli getVariable ["bmkhs_dllFrame", -10]) != 1,
    ((crew _heli) findIf {isPlayer _x}) >= 0, accTime > 1.1, _sat, _heli getVariable ["bmkhs_rigidBodyMoved", false],
    _awake, _placed, _piloted,
    ["kb", "hotasGamepad", "mouse"] find bmkhs_pitchScheme,
    ["kb", "hotasGamepad", "mouse"] find bmkhs_rollScheme,
    ["kbGamepad", "hotas", "mouse"] find bmkhs_pedalScheme,
    bmkhs_keyboardCollective,
    _heli getVariable "bmkhs_inputPitch", _heli getVariable "bmkhs_inputRoll", _heli getVariable "bmkhs_inputPedal",
    _heli getVariable "bmkhs_inputPedalBind",
    _heli getVariable "bmkhs_inputCollective", _heli getVariable "bmkhs_inputCollectiveMoved", _heli getVariable "bmkhs_inputCollectiveKey",
    _ground
]
