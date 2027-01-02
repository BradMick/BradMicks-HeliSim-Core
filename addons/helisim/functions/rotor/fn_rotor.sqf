#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
#include "\bmkhs_helisim\functions\systems\systems.hpp"

params ["_heli", "_rotorIndex", "_rotor", "_section"];

if (!local _heli) exitWith {};

private _pivot            = _rotor get "pivot";
private _rot              = _rotor get "rotation";
private _type             = _rotor get "type";
private _dir              = _rotor get "dir";
private _numBlades        = _rotor get "numBlades";
private _mastLength       = _rotor get "mastLength";
private _gearRatio        = _rotor get "gearRatio";
private _delta3           = _rotor get "delta3";
private _bladeRadius      = _rotor get "bladeRadius";
private _bladeChord       = _rotor get "bladeChord";
private _bladeRootAngle   = _rotor get "bladeRootAngle";
private _bladeTwist       = _rotor get "bladeTwist";
private _bladeMass        = _rotor get "bladeMass";
private _hingeOffsetRatio = _rotor get "hingeOffsetRatio";
private _droopAngle       = _rotor get "droopAngle";
private _animSource       = _rotor get "animSource";
//The main rotor's alone
private _groundEffect     = [0.0, _rotor get "groundEffect"]        select (_type == MAIN);
private _torqueCorrection = [[],  _rotor get "torqueCorrection"]    select (_type == MAIN);
private _sideForceCorr    = [[],  _rotor get "sideForceCorrection"] select (_type == MAIN);

private _deltaTime = _heli getVariable "bmkhs_deltaTime";

([_heli, _rotor] call bmkhs_fnc_rotorControl)
	params [ "_pitchFeather"
		   , "_rollFeather"
		   , "_collFeather"];

private _p = _rot select 0;
private _r = _rot select 1;
private _y = _rot select 2;

private _fVec = [[0.0, 1.0, 0.0], _p, _r, _y] call bmkhs_fnc_mathVectorRotate;
private _rVec = [[1.0, 0.0, 0.0], _p, _r, _y] call bmkhs_fnc_mathVectorRotate;
private _uVec = [[0.0, 0.0, 1.0], _p, _r, _y] call bmkhs_fnc_mathVectorRotate;

private _pos          = _pivot vectorAdd (_uVec vectorMultiply _mastLength);
private _xmsnRpm      = _heli getVariable "bmkhs_xmsnOutputRpm";
private _rpm          = _xmsnRpm / _gearRatio;
private _omega        = if (_rpm == 0.0) then { 0.0 } else { (2.0 * pi) * (_rpm / 60.0) };
private _rotorAzimuth = (_heli animationSourcePhase _animSource) * 360.0 * (if (_dir == CW) then { 1 } else { -1 });

([_heli, _rotorIndex, _rotor, _omega, _pos, _rVec, _uVec, _rotorAzimuth] call bmkhs_fnc_rotorDamageSolver) params ["_destroyed", "_bladeDamage"];
if (!_destroyed) then {

//The disc's speed in its own plane, m/s
private _velModel    = _heli getVariable "bmkhs_velModelSpace";
private _V_fwd       = vectorMagnitude (_velModel vectorDiff (_uVec vectorMultiply (_velModel vectorDotProduct _uVec)));
private _ground      = [_heli, _rotorIndex, _groundEffect, _pos, _bladeRadius, _V_fwd] call bmkhs_fnc_rotorGroundEffectSolver;
//What of the ideal induced flow the blades meet: the ground takes some away, the losses add
_ground = _ground * ([_heli, _rotorIndex, _ground, _V_fwd] call bmkhs_fnc_rotorInducedLossSolver);
//The pack's correction to the torque the engines supply. The air driving the rotor, there is none
private _torqueScale = 1.0;
if (_torqueCorrection isNotEqualTo [] && {((_heli getVariable "bmkhs_rotorReactionTorque") select _rotorIndex) > 0.0}) then {
	_torqueScale = ([_torqueCorrection, _V_fwd] call bmkhs_fnc_mathLinearInterp) select 1;
};

// Reset accumulators before blade loop
[_heli, "bmkhs_rotorReactionTorque", _rotorIndex, 0.0] call bmkhs_fnc_utilSetArrayVariable;
[_heli, "bmkhs_rotorThrustAccum",    _rotorIndex, 0.0] call bmkhs_fnc_utilSetArrayVariable;
[_heli, "bmkhs_rotorThrustPerDeg",   _rotorIndex, 0.0] call bmkhs_fnc_utilSetArrayVariable;

//Coning, then the disc's tilt
private _hinge = _hingeOffsetRatio * _bladeRadius;
([ _heli
 , _rotorIndex
 , _type
 , _deltaTime
 , _numBlades
 , _omega
 , _bladeMass
 , _bladeRadius
 , _bladeChord
 , _hinge
 , _droopAngle ] call bmkhs_fnc_rotorConeDynamics)
	params ["_beta0", "_coneRate"];

([ _heli
 , _rotorIndex
 , _type
 , _dir
 , _deltaTime
 , _numBlades
 , _omega
 , _bladeMass
 , _bladeRadius
 , _bladeChord
 , _hinge
 , _beta0 <= (0.0 - _droopAngle)
 , _rVec
 , _fVec ] call bmkhs_fnc_rotorFlapDynamics)
	params ["_flapCos", "_flapSin", "_cosRate", "_sinRate", "_pullCos", "_pullSin"];

//Blade pitch at 75% radius, deg: the mean, and the cyclic's two parts - bmkhs_fnc_rotorBladeAngles
(_heli getVariable "bmkhs_rotorFeather") set [_rotorIndex, [_bladeRootAngle + _collFeather - (_beta0 * _delta3) + (_bladeTwist * 0.75), _pitchFeather, _rollFeather * ([1, -1] select (_dir == CW))]];

private _momentum = [ _heli
                    , _type
                    , _dir
                    , _omega
                    , _bladeMass
                    , _bladeRadius
                    , _hinge
                    , _beta0
                    , _coneRate
                    , _flapCos
                    , _flapSin
                    , _cosRate
                    , _sinRate
                    , _rVec
                    , _fVec ] call bmkhs_fnc_rotorMomentumSolver;

//What the fin in a tail rotor's air leaves of its push
private _finBlockage  = [_rotor get "finArea", _bladeRadius, vectorMagnitude _velModel] call bmkhs_fnc_rotorFinBlockageSolver;

private _bladeSpacing = 360.0 / _numBlades;
for "_bladeIndex" from 0 to (_numBlades - 1) do {
	(_bladeDamage select _bladeIndex) params ["_liftScale", "_linked", "_attached"];
	if (!_attached) then {
		[_heli, "bmkhs_rotorFlapMoment", _rotorIndex, _bladeIndex, 0.0] call bmkhs_fnc_utilSetMultiArrayVariable;
		continue;
	};
	private _psi = _rotorAzimuth + (_bladeSpacing * _bladeIndex);

	private _bladeDir = [_rVec, _uVec, _psi] call bmkhs_fnc_mathVectorRotateAroundAxis;
	private _chordDir = [_fVec, _uVec, _psi] call bmkhs_fnc_mathVectorRotateAroundAxis;
	private _dirSign  = if (_dir == CW) then { _chordDir = _chordDir vectorMultiply -1; -1 } else { 1 };

	//The blade's azimuth from the tail along the rotation, 90 the advancing side
	private _psiBlade     = [90.0 - _psi, _psi - 90.0] select (_dir == CW);
	private _cosPsi       = cos _psiBlade;
	private _sinPsi       = sin _psiBlade;

	//Its flap angle, deg, and how fast it flaps, rad/s: the cone, the disc's tilt where it is, and its going round that tilt
	private _flapAngle    = _beta0 + (_flapCos * _cosPsi) + (_flapSin * _sinPsi);
	private _flapRate     = _coneRate + (_cosRate * _cosPsi) + (_sinRate * _sinPsi) + (_omega * (rad ((_flapSin * _cosPsi) - (_flapCos * _sinPsi))));

	//Flapped about the hub, up for either way of turning
	private _tangent      = _chordDir vectorMultiply _dirSign;
	private _bladeDirFlap = [_bladeDir, _tangent, _flapAngle] call bmkhs_fnc_mathVectorRotateAroundAxis;
	private _bladeUp      = [_uVec,     _tangent, _flapAngle] call bmkhs_fnc_mathVectorRotateAroundAxis;

	//The blade as it is: out to its hinge along the mast's plane, and from there at its flap angle
	private _hingePos     = _pos vectorAdd (_bladeDir vectorMultiply _hinge);
	if (BMKHS_FM_DEBUG) then {
		[_heli, _pos,      _hingePos, "white"] call bmkhs_fnc_debugDrawLine;
		[_heli, _hingePos, _hingePos vectorAdd (_bladeDirFlap vectorMultiply (_bladeRadius - _hinge)), "white"] call bmkhs_fnc_debugDrawLine;
	};

	// Store this blade's azimuth so the decomposition next frame uses the correct position
	[_heli, "bmkhs_rotorBladeAzimuth", _rotorIndex, _bladeIndex, _psiBlade] call bmkhs_fnc_utilSetMultiArrayVariable;

	//The advancing side is the left on a clockwise rotor, so roll goes in the other way
	if (_omega > 1.0) then {
		[ _heli
		, _rotorIndex
		, _bladeIndex
		, _deltaTime
		, _numBlades
		, _hingePos
		, _hinge
		, _flapRate
		, (_pullCos * _cosPsi) + (_pullSin * _sinPsi)
		, _uVec
		, _bladeDirFlap
		, _bladeUp
		, _chordDir
		, _psiBlade
		, _omega
		, _section
		, _bladeRadius
		, _rotor get "elements"
		, _bladeRootAngle
		, [_rotor get "collMin", _collFeather - (_beta0 * _delta3)] select _linked
		, [0.0, _pitchFeather] select _linked
		, [0.0, _rollFeather * _dirSign] select _linked
			, _ground
			, _torqueScale
			, _momentum
			, _liftScale
			, _linked
				, rad _flapAngle
				, (_omega * ((_sinRate * _cosPsi) - (_cosRate * _sinPsi))) - (_omega^2 * (rad ((_flapSin * _sinPsi) + (_flapCos * _cosPsi))))
				, _finBlockage ] call bmkhs_fnc_rotorBlade;
	};
};

//The blades' torque about the mast, referred to the engine shaft through the gear ratio
private _reactionTorque = (_heli getVariable "bmkhs_rotorReactionTorque") select _rotorIndex;
private _totalPower     = _reactionTorque * _omega;

//The pack's side force correction - a share, by airspeed, of that torque over the rotor's radius, to the retreating side.
//It balances the tail rotor's push, which goes with the torque. It acts at the pack's sideForceHeight, so it rolls the aircraft as the
//center of mass moves up or down from there
if (_sideForceCorr isNotEqualTo []) then {
    private _sideForce = (_rVec vectorMultiply ([-1.0, 1.0] select (_dir == CW)))
                         vectorMultiply ((([_sideForceCorr, _V_fwd] call bmkhs_fnc_mathLinearInterp) select 1) * (_reactionTorque / _bladeRadius) * _deltaTime);
    private _com         = getCenterOfMass _heli;
    private _sideForceAt = [_com select 0, _com select 1, _rotor getOrDefault ["sideForceHeight", _com select 2]];
    [_heli, _sideForce, _sideForceAt] call bmkhs_fnc_utilAddForce;
    if (BMKHS_FORCES_DEBUG) then {
        private _acc = _heli getVariable "bmkhs_dbgForces";
        _acc pushBack [format ["main%1 side force", _rotorIndex], _sideForce, (_sideForceAt vectorDiff _com) vectorCrossProduct _sideForce];
        _heli setVariable ["bmkhs_dbgForces", _acc];
    };
};

private _reqEngTorque   = if (_gearRatio > 0.0) then { _reactionTorque / _gearRatio } else { 0.0 };
//Unfiltered - the trim solve's torque (bmkhs_fnc_trimForces)
[_heli, "bmkhs_reqEngTorqueInstant", _rotorIndex, _reqEngTorque] call bmkhs_fnc_utilSetArrayVariable;

//DIAG (power-vs-collective): main rotor only. kW = total rotor power; thrust = accumulated
//lift (N); vi = induced velocity, each blade. At full collective OGE this should climb
//high enough to exceed 2x engine power (~2100 kW) and droop NR. Remove when fixed.
if (_type == MAIN && {!(_heli getVariable "bmkhs_trimSolving")}) then {
    private _thr = (_heli getVariable "bmkhs_rotorThrustAccum") select _rotorIndex;
    private _viArr = (_heli getVariable "bmkhs_rotorInducedFlow") select _rotorIndex;
    systemChat format ["ROTOR kW=%1 thrust=%2N vi=[%3] coll=%4",
        (_totalPower/1000) toFixed 0, _thr toFixed 0,
        (_viArr apply {_x toFixed 1}) joinString ",",
        (_heli getVariable "bmkhs_collectiveOutput") toFixed 2];
};

// Smooth rotor torque demand before publishing — BET produces frame-to-frame
// noise that would otherwise couple directly into the transmission and governor.
// 0.1 s time constant keeps physical transients while killing high-freq noise.
private _tqSmoothed     = (_heli getVariable ["bmkhs_reqEngTorque", [0.0, 0.0]]) select _rotorIndex;
private _tqAlpha        = 1.0 - exp (-_deltaTime / 0.1);
_tqSmoothed             = _tqSmoothed + (_reqEngTorque - _tqSmoothed) * _tqAlpha;
[_heli, "bmkhs_reqEngTorque", _rotorIndex, _tqSmoothed, true] call bmkhs_fnc_utilSetArrayVariable;

private _rotorThrust = (_heli getVariable "bmkhs_rotorThrustAccum") select _rotorIndex;
[_heli, "bmkhs_rtrThrust", _rotorIndex, _rotorThrust, true] call bmkhs_fnc_utilSetArrayVariable;

private _Icm  = (1.0 / 3.0) * _bladeMass * (_bladeRadius * _bladeRadius);
private _Iy   = (1.0 / 12.0) * _bladeMass * (_bladeChord * _bladeChord);
private _Itot = _Icm;
private _Jtot = (_Iy + _Itot) * ({ _x select 2 } count _bladeDamage);
[_heli, "bmkhs_rtrMoi", _rotorIndex, _Jtot, true] call bmkhs_fnc_utilSetArrayVariable;

//The torque reaction on the fuselage needs no addTorque: the blade forces are applied at the
//blades and carry it.

} else {
	//Nothing left to turn, lift or ask for torque
	{ [_heli, _x, _rotorIndex, 0.0] call bmkhs_fnc_utilSetArrayVariable } forEach [
		"bmkhs_rotorReactionTorque", "bmkhs_rotorThrustAccum", "bmkhs_rotorThrustPerDeg", "bmkhs_reqEngTorque", "bmkhs_reqEngTorqueInstant", "bmkhs_rtrThrust", "bmkhs_rtrMoi"
	];
};

if (BMKHS_FM_DEBUG) then {
[_heli, _pivot, _pos,                 "white"] call bmkhs_fnc_debugDrawLine;
[_heli, _pos,   _pos vectorAdd _fVec, "green"] call bmkhs_fnc_debugDrawLine;
[_heli, _pos,   _pos vectorAdd _rVec, "red"]   call bmkhs_fnc_debugDrawLine;
[_heli, _pos,   _pos vectorAdd _uVec, "blue"]  call bmkhs_fnc_debugDrawLine;
};
