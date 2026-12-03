/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_simpleRotor

Description:
    Simple rotor provides a simple, grounded in reality simulation of a
    helicopters rotor. Translational Lift, Ground Effect and Vortex Ring State
    are all simulated.

Parameters:
    _heli - The helicopter to get information from [Unit].

Returns:
    ...

Examples:
    ...

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"
#include "\bmkhs_helisim\functions\damage\gStress.hpp"

params ["_heli", "_rotorIndex", "_rotor", "_destroyed"];

if (!local _heli) exitWith {};

//Keys are the config's own property names - see helisim_simpleRotor.hpp.
private _type             = _rotor get "type";
private _dir              = _rotor get "dir";
private _numBlades        = _rotor get "numBlades";
private _gearRatio        = _rotor get "gearRatio";
private _pivot            = _rotor get "pivot";
private _mastLength       = _rotor get "mastLength";
private _rot              = _rotor get "rotation";
private _lonCyclicMin     = _rotor get "lonCyclicMin";
private _lonCyclicMid     = _rotor get "lonCyclicMid";
private _lonCyclicMax     = _rotor get "lonCyclicMax";
private _latCyclicMin     = _rotor get "latCyclicMin";
private _latCyclicMid     = _rotor get "latCyclicMid";
private _latCyclicMax     = _rotor get "latCyclicMax";
private _bladeRadius      = _rotor get "bladeRadius";
private _bladeChord       = _rotor get "bladeChord";
private _bladeMass        = _rotor get "bladeMass";
private _hingeOffsetRatio = _rotor get "hingeOffsetRatio";
private _liftCoefTable    = _rotor get "liftCoefTable";
private _dragCoefTable    = _rotor get "dragCoefTable";
private _gndEffValue      = _rotor get "gndEffValue";
private _controlMap       = _rotor get "controlMap";
private _isMain           = _type == MAIN;

//Delta time
private _deltaTime          = _heli getVariable "bmkhs_deltaTime";

//Control outputs
private _controls = [_heli, _rotor] call bmkhs_fnc_simpleRotorControl;
_controls
	params [ "_pitchOutput"
		   , "_rollOutput"
		   , "_collOutput"
		   , "_tandemPitchOutput"
		   , "_tandemYawOutput"
		   , "_lctOutput"];

//Cyclic blade pitch, deg - the LCT is longitudinal cyclic, - forward; tandem yaw is lateral cyclic
private _lonCyclic = ([-1, 1, _pitchOutput, _lonCyclicMin, _lonCyclicMid, _lonCyclicMax] call bmkhs_fnc_mathLinearInterpFromCenter) - _lctOutput;
private _latCyclic = ([-1, 1, _rollOutput, _latCyclicMin, _latCyclicMid, _latCyclicMax] call bmkhs_fnc_mathLinearInterpFromCenter)
                   + ([-1, 1, _tandemYawOutput, _latCyclicMin, _latCyclicMid, _latCyclicMax] call bmkhs_fnc_mathLinearInterpFromCenter);
//Rotor orientation
private _p              = _rot select 0;
private _r              = _rot select 1;
private _y              = _rot select 2;
//Mast frame
private _fVec           = [[0.0, 1.0, 0.0], _p, _r, _y] call bmkhs_fnc_mathVectorRotate;
private _rVec           = [[1.0, 0.0, 0.0], _p, _r, _y] call bmkhs_fnc_mathVectorRotate;
private _uVec           = [[0.0, 0.0, 1.0], _p, _r, _y] call bmkhs_fnc_mathVectorRotate;
//Calculate positions
private _pos     		= _pivot vectorAdd (_uVec vectorMultiply _mastLength);
private _heliCom 		= getCenterOfMass _heli;
//Environment
private _airDensity     = _heli getVariable "bmkhs_rho";

//Velocity in hub axes
private _velModel    = _heli getVariable "bmkhs_velModelSpace";
private _velX       = _velModel vectorDotProduct _rVec;
private _velY        = _velModel vectorDotProduct _fVec;
private _velZ        = _velModel vectorDotProduct _uVec;
private _velXY       = vectorMagnitude [_velX, _velY] min VEL_VNE;
if ([_velX]  call bmkhs_fnc_mathIsNan || [_velX]  call bmkhs_fnc_mathIsInf) then { _velX  = 0.0; };
if ([_velY]  call bmkhs_fnc_mathIsNan || [_velY]  call bmkhs_fnc_mathIsInf) then { _velY  = 0.0; };
if ([_velXY] call bmkhs_fnc_mathIsNan || [_velXY] call bmkhs_fnc_mathIsInf) then { _velXY = 0.0; };
if ([_velZ]  call bmkhs_fnc_mathIsNan || [_velZ]  call bmkhs_fnc_mathIsInf) then { _velZ  = 0.0; };

//Rpm, and blade geometry/velocity
private _autoTorque     = _rotor get "autoTorque";
private _xmsnRpm        = _heli getVariable "bmkhs_xmsnOutputRpm";
private _rpm            = _xmsnRpm / _gearRatio;
//A destroyed rotor produces nothing
if (_destroyed) then {
    _autoTorque = 0.0;
    _xmsnRpm    = 0.0;
    _rpm        = 0.0;
};
private _omega          = if (_rpm == 0.0) then { 0.0 } else { (2.0 * pi) * (_rpm / 60.0) };
private _bladeArea      = _bladeRadius * _bladeChord;
private _rotorArea      = pi * (_bladeRadius * _bladeRadius);
private _tipVel         = _omega * _bladeRadius;
private _bladeRad_75    = _bladeRadius * 0.75;
private _bladeVel_75    = _omega * _bladeRad_75;

//Table key - the control through the rotor's optional controlMap, which shapes the response
//between the table's rows. Autorotation and mixing still see the control itself.
private _tableKey       = if (_controlMap isEqualTo []) then { _collOutput } else {
    ([_controlMap, _collOutput] call bmkhs_fnc_mathLinearInterp) select 1
};

//Gross weight over the weight the tables were fitted at, and the air they were fitted in - sea level,
//15 C - over the air it is flown in: a rotor is loaded by its weight over the density it carries it
//in, so thin air counts as weight. 1.0 where the pack names no fitted weight.
private _fitGrossMass   = _heli getVariable "bmkhs_fitGrossMass";
private _weightRatio    = if (_fitGrossMass > 0.0) then { ((_heli getVariable "bmkhs_gwt") / _fitGrossMass) * (ISA_STD_DAY_AIR_DENSITY / _airDensity) } else { 1.0 };

//Blade lift coefficient - the table's, the four positions' average. Air down through a lifting rotor's disc costs
//angle of attack, taken off the collective at the blade pitch range - more of it the more weight is carried.
private _liftKey        = _tableKey;
private _weightLoss     = 0.0;
if (_type != TAIL && {_bladeVel_75 > 1.0}) then {
    _liftKey            = _tableKey - ((sqrt _weightRatio) * (deg ((_velZ max 0.0) / _bladeVel_75)) / BLADE_PITCH_RANGE);
    //The blades give less for the collective over the fitted weight and more under it - in with airspeed, so the hover stands
    _weightLoss         = ([ROTOR_WEIGHT_LIFT_GAIN, ROTOR_WEIGHT_LIFT_LOSS] select (_weightRatio > 1.0)) * (_weightRatio - 1.0) * ((_velXY / VEL_ETL) min 1.0);
};
private _liftCoef       = ([_liftCoefTable, _liftKey, _velXY] call bmkhs_fnc_mathLinearInterp2D) * (1.0 - _weightLoss);
//Axial speed along the thrust actually produced - a tail rotor's reverses with pedal
private _axialVel       = _velZ * ([1.0, -1.0] select (_liftCoef < 0));

//Total torque of the four blade positions
private _viScalarDenom  = linearConversion [-7.62, -19.30, _axialVel, VEL_VRS, VEL_VRS * 0.1, true];
private _rotorTorque    = 0.0;
private _torqueSign     = [1.0, -1.0] select (_dir == CW);

//Induced velocity factor - the hub's. A lifting rotor's climb inflow is in the lift key above, so
//only descent and VRS act here; a tail rotor takes both.
private _viAxial        = if (_type == TAIL) then { _axialVel } else { _axialVel min 0.0 };
private _viScalar       = if (_axialVel < -VEL_VRS && _velXY < VEL_ETL) then { 0.0 } else { 1 - (_viAxial / _viScalarDenom) };

//Because the model is 4 fixed points, we have to scale based on the number of blades
private _bladeScalar    = _numBlades / 4;

//Failed blades - each spread over the two positions it is passing. Psi runs clockwise from above.
private _liftMults  = [1.0, 1.0, 1.0, 1.0];
private _pcShares   = [0.0, 0.0, 0.0, 0.0];
private _cycMults   = [1.0, 1.0, 1.0, 1.0];
private _dragMults  = [1.0, 1.0, 1.0, 1.0];
private _separated  = 0;
private _blades     = (_heli getVariable "bmkhs_bladeState") select _rotorIndex;
private _azimuth    = (((_heli getVariable "bmkhs_rtrAzimuth") select _rotorIndex)
                       + (([-1.0, 1.0] select (_dir == CW)) * _rpm * 6.0 * _deltaTime)) mod 360.0;
[_heli, "bmkhs_rtrAzimuth", _rotorIndex, _azimuth] call bmkhs_fnc_utilSetArrayVariable;
if ((_blades findIf {(_x select 0) != BLADE_OK}) > -1) then {
    private _share = 4.0 / _numBlades;
    {
        _x params ["_mode", "_track"];
        if (_mode == BLADE_OK) then { continue };
        if (_mode == BLADE_SEPARATED) then { _separated = _separated + 1 };
        private _bladeAz = _azimuth + (_forEachIndex * 360.0 / _numBlades);
        private _m = switch (_mode) do {
            case BLADE_OUT_OF_TRACK: { 1.0 + _track };
            case BLADE_TIP_CAP:      { (1.0 + _track) * BLADE_TIP_CAP_LIFT };
            default                  { 0.0 };
        };
        for "_i" from 0 to 3 do {
            private _diff = abs (((((_bladeAz - (_i * 90.0)) mod 360.0) + 540.0) mod 360.0) - 180.0);
            private _w    = ((1.0 - (_diff / 90.0)) max 0.0) * _share;
            if (_w == 0.0) then { continue };
            _liftMults set [_i, (_liftMults select _i) + (_w * (_m - 1.0))];
            if (_mode == BLADE_PC_LINK)   then { _pcShares set [_i, (_pcShares select _i) + _w] };
            if (_mode >= BLADE_PC_LINK)   then { _cycMults set [_i, (_cycMults select _i) - _w] };
            if (_mode == BLADE_SEPARATED) then { _dragMults set [_i, (_dragMults select _i) - _w] };
        };
    } forEach _blades;
    _liftMults = _liftMults apply { _x max 0.0 };
    _cycMults  = _cycMults  apply { _x max 0.0 };
    _dragMults = _dragMults apply { _x max 0.0 };
};
//A snapped PC link flies at zero collective
private _pcLiftCoef = if (_pcShares isEqualTo [0.0, 0.0, 0.0, 0.0]) then { 0.0 } else {
    [_liftCoefTable, 0.0 - (_tableKey - _liftKey), _velXY] call bmkhs_fnc_mathLinearInterp2D
};
//Dynamic pressure on a blade, at 75% radius, times its area
private _bladeDynPressure = 0.5 * _airDensity * _bladeArea * (_bladeVel_75 * _bladeVel_75);
private _dragCoef         = [_dragCoefTable, _tableKey, _velXY] call bmkhs_fnc_mathLinearInterp2D;

//Ground effect - strongest on the deck, gone by one rotor diameter up
private _heightAgl    = _heli getVariable "bmkhs_radAlt";
private _gndEffLimit  = _bladeRadius * 2.0;
private _gndEffScalar = if (_heightAgl >= _gndEffLimit) then { 1.0 } else {
    1.0 + ((_gndEffValue - 1.0) * (1.0 - ((_heightAgl max 0.0) / _gndEffLimit)))
};
//Tandem fore/aft stick - lift moved from one rotor to the other, the same on every blade
private _tandemLiftCoef = _tandemPitchOutput * (_rotor get "tandemPitchLiftCoef");

//Blade positions, i * 90 deg about the mast: 0 right, 1 aft, 2 left, 3 front
private _frames = [];
for "_i" from 0 to 3 do {
    private _locR = [_rVec, _uVec, _i * 90.0] call bmkhs_fnc_mathVectorRotateAroundAxis;
    private _locF = [_fVec, _uVec, _i * 90.0] call bmkhs_fnc_mathVectorRotateAroundAxis;
    _frames pushBack [_locR, _locF, _locF vectorMultiply _torqueSign];
};
//Azimuth from the tail along the rotation; cyclic pitch goes in a quarter turn ahead of where the blade rises
private _psi    = [[90.0, 0.0, 270.0, 180.0], [270.0, 0.0, 90.0, 180.0]] select (_dir == CW);
private _cyclic = [0.0, 0.0, 0.0, 0.0];
if (_isMain) then {
    _cyclic = [0, 1, 2, 3] apply {
        private _ahead = ([_x + 3, _x + 1] select (_dir == CW)) mod 4;
        (_latCyclic * (cos (_ahead * 90.0))) + (_lonCyclic * (sin (_ahead * 90.0)))
    };
};

//Downwash - momentum theory on the thrust, heavier at the back of the disc (Padfield eq 3.143-3.145)
private _vi         = 0.0;
private _kWake      = 0.0;
private _downstream = [0.0, 0.0, 0.0];
if (_isMain && {_tipVel > 1.0}) then {
    private _thrust      = abs (4.0 * _liftCoef * _bladeDynPressure * _bladeScalar * _viScalar);
    if (_thrust > 0.0) then {
        private _vh2     = _thrust / (2.0 * _airDensity * _rotorArea);
        _vi              = sqrt _vh2;
        for "_n" from 1 to 30 do {
            private _vt  = sqrt ((_velXY * _velXY) + ((_velZ + _vi) * (_velZ + _vi)));
            _vi          = (0.5 * _vi) + (0.5 * (_vh2 / (_vt max 0.5)));
        };
    };
    private _velInPlane  = _velModel vectorDiff (_uVec vectorMultiply _velZ);
    private _inPlane     = vectorMagnitude _velInPlane;
    if (_inPlane > 0.01) then { _downstream = _velInPlane vectorMultiply (-1.0 / _inPlane); };
    private _chi         = _velXY atan2 (_vi + _velZ);
    _kWake               = if (_chi < 90.0) then { tan (_chi / 2.0) } else { 1.0 / (tan (_chi / 2.0)) };
};

//Blade on its hinge - uniform outboard of it
private _hinge   = _hingeOffsetRatio * _bladeRadius;
private _flapS   = _bladeMass * (_bladeRadius - _hinge) / 2.0;
private _flapI   = _bladeMass * ((_bladeRadius - _hinge) ^ 2) / 3.0;
private _flapK   = _flapI * _omega * _omega;
private _flapLb2 = if (_flapI > 0.0) then { 1.0 + (_hinge * _flapS / _flapI) } else { 1.0 };

//Each blade's lift for a disc flap state {coning, back, side} deg, the table's average held. Per position:
//[flap, lift normal, angle off the mean airflow, airspeed share, lift N]
private _bladeLifts = {
    params ["_flap"];
    _flap params ["_b0", "_b1c", "_b1s"];
    private _st      = [];
    private _phiMean = 0.0;
    private _uT2Mean = 0.0;
    for "_i" from 0 to 3 do {
        (_frames select _i) params ["_locR", "_locF", "_trav"];
        private _c       = cos (_psi select _i);
        private _s       = sin (_psi select _i);
        private _beta    = _b0 + (_b1c * _c) + (_b1s * _s);
        private _betaDot = _omega * (rad ((_b1s * _c) - (_b1c * _s)));
        private _n       = [_uVec, _locF, _beta] call bmkhs_fnc_mathVectorRotateAroundAxis;
        private _uT      = _bladeVel_75 + ([0.0, _velModel vectorDotProduct _trav] select _isMain);
        private _viHere  = _vi * (1.0 + (0.75 * _kWake * (_locR vectorDotProduct _downstream)));
        private _uP      = (_velModel vectorDotProduct _n) + _viHere + ((_bladeRad_75 - _hinge) * _betaDot);
        private _phi     = _uP atan2 _uT;
        _phiMean         = _phiMean + (_phi / 4.0);
        _uT2Mean         = _uT2Mean + ((_uT * _uT) / 4.0);
        _st pushBack [_beta, _n, _phi, _uT];
    };
    private _base = 0.0;
    private _raw  = [];
    {
        _x params ["_beta", "_n", "_phi", "_uT"];
        private _clMean = ((_liftCoef * (_liftMults select _forEachIndex)) + (_pcLiftCoef * (_pcShares select _forEachIndex))) * _viScalar;
        private _qShare = if (_uT2Mean > 0.0) then { (_uT * _uT) / _uT2Mean } else { 1.0 };
        private _dAlpha = ((_cyclic select _forEachIndex) * (_cycMults select _forEachIndex)) - (_phi - _phiMean);
        _base           = _base + ((_clMean * _bladeDynPressure) / 4.0);
        _raw pushBack [(_clMean + (BLADE_LIFT_SLOPE * _dAlpha)) * _bladeDynPressure * _qShare, _qShare, _phi - _phiMean];
    } forEach _st;
    private _shift = _base;
    { _shift = _shift - ((_x select 0) / 4.0) } forEach _raw;
    private _out = [];
    {
        (_raw select _forEachIndex) params ["_lift", "_qShare", "_dPhi"];
        private _tandem = _tandemLiftCoef * _bladeDynPressure * (_cycMults select _forEachIndex);
        _out pushBack [_x select 0, _x select 1, _dPhi, _qShare, ((_lift + _shift) * _gndEffScalar) + _tandem];
    } forEach _st;
    _out
};

//Flap - the disc's coning and two tilts where each blade's lift moment about its hinge meets its spin pull,
//solved every frame from last frame's
private _flap = [0.0, 0.0, 0.0];
if (_isMain && {_omega > 1.0} && {_flapI > 0.0}) then {
    _flap = +(_rotor get "flapAngles");
    private _flapResidual = {
        params ["_f"];
        private _m = ([_f] call _bladeLifts) apply { (_x select 4) * (_bladeRad_75 - _hinge) };
        private _m0  = 0.0;
        private _m1c = 0.0;
        private _m1s = 0.0;
        {
            _m0  = _m0  + (_x / 4.0);
            _m1c = _m1c + ((_x * (cos (_psi select _forEachIndex))) / 2.0);
            _m1s = _m1s + ((_x * (sin (_psi select _forEachIndex))) / 2.0);
        } forEach _m;
        [ (_flapK * _flapLb2 * (rad (_f select 0))) + (_flapS * GRAVITY) - _m0
        , (_flapK * (_flapLb2 - 1.0) * (rad (_f select 1))) - _m1c
        , (_flapK * (_flapLb2 - 1.0) * (rad (_f select 2))) - _m1s ]
    };
    for "_it" from 1 to 6 do {
        private _r0 = [_flap] call _flapResidual;
        private _j  = [0, 1, 2] apply {
            private _fp = +_flap;
            _fp set [_x, (_fp select _x) + 0.001];
            private _rp = [_fp] call _flapResidual;
            [0, 1, 2] apply { ((_rp select _x) - (_r0 select _x)) / 0.001 }
        };
        //Cramer's rule on J dx = -r0, J's columns the three unknowns
        _j params ["_c0", "_c1", "_c2"];
        private _det = { params ["_a", "_b", "_c"];
            ((_a select 0) * (((_b select 1) * (_c select 2)) - ((_b select 2) * (_c select 1))))
          - ((_b select 0) * (((_a select 1) * (_c select 2)) - ((_a select 2) * (_c select 1))))
          + ((_c select 0) * (((_a select 1) * (_b select 2)) - ((_a select 2) * (_b select 1))))
        };
        private _d = [_c0, _c1, _c2] call _det;
        if (abs _d < 1e-9) then { break };
        private _rhs = _r0 apply { 0.0 - _x };
        private _dx  = [[_rhs, _c1, _c2] call _det, [_c0, _rhs, _c2] call _det, [_c0, _c1, _rhs] call _det] apply { ((_x / _d) max -5.0) min 5.0 };
        _flap = [0, 1, 2] apply { (_flap select _x) + (_dx select _x) };
        if ((selectMax (_dx apply { abs _x })) < 0.0001) then { break };
    };
    if ((_flap findIf { [_x] call bmkhs_fnc_mathIsNan || [_x] call bmkhs_fnc_mathIsInf }) > -1) then { _flap = [0.0, 0.0, 0.0] };
    _rotor set ["flapAngles", _flap];
};
private _stations = [_flap] call _bladeLifts;

for "_i" from 0 to 3 do {
    (_frames select _i) params ["_locR", "_locF", "_trav"];
    (_stations select _i) params ["_beta", "_n", "_dPhi", "_qShare", "_lift"];
    //Build the blade and thrust position, flapped about its hinge
    private _bladeDir          = [_locR, _locF, _beta] call bmkhs_fnc_mathVectorRotateAroundAxis;
    private _hingePos          = _pos vectorAdd (_locR vectorMultiply _hinge);
    private _blade             = _hingePos vectorAdd (_bladeDir vectorMultiply (_bladeRadius - _hinge));
    private _bladeThrustPos    = _hingePos vectorAdd (_bladeDir vectorMultiply (_bladeRad_75 - _hinge));

    //Blade drag - its own airspeed share; the torque reads the table's average
    private _bladeDrag      = _dragCoef * _bladeDynPressure * (_dragMults select _i) * _bladeScalar;
    _rotorTorque            = _rotorTorque + (_bladeDrag * _bladeRad_75);
    if (_type == MAIN) then {
        private _upflow     = (-_velZ) max 0.0;
        _rotorTorque        = _rotorTorque - (_autoTorque * _upflow * (1.0 - _collOutput) * _bladeScalar);
    };

    //Lift across the blade's own airflow
    private _liftDir         = (_n vectorMultiply (cos _dPhi)) vectorDiff (_trav vectorMultiply (sin _dPhi));
    private _bladeLiftVector = _liftDir vectorMultiply (_lift * _bladeScalar * _deltaTime);
    //Build the drag vector
    private _bladeDragVector = _locF vectorMultiply (-_bladeDrag * _qShare * _deltaTime * _torqueSign);

    //Thrust and drag act at the thrust position
    [_heli, _bladeLiftVector, _bladeThrustPos] call bmkhs_fnc_utilAddForce;
    [_heli, _bladeDragVector, _bladeThrustPos] call bmkhs_fnc_utilAddForce;

    if (BMKHS_FM_DEBUG) then {
        [_heli, _pos, _blade, "white"] call bmkhs_fnc_debugDrawLine;
        [_heli, _bladeThrustPos, _bladeThrustPos vectorAdd (_bladeLiftVector vectorMultiply (1.0 / 100.0)), "green"] call bmkhs_fnc_debugDrawLine;
        [_heli, _bladeThrustPos, _bladeThrustPos vectorAdd (_bladeDragVector vectorMultiply (1.0 / 100.0)), "red"] call bmkhs_fnc_debugDrawLine;
		[_heli, _bladeThrustPos,   0.5, "red"] call bmkhs_fnc_debugDrawCross;
	};

	if (BMKHS_FORCES_DEBUG) then {
		private _acc = _heli getVariable "bmkhs_dbgForces";
		_acc pushBack [format ["%1%2 blade %3", ["main","tail"] select (_type == TAIL), _rotorIndex, _i], _bladeLiftVector vectorAdd _bladeDragVector, _bladeThrustPos vectorDiff _heliCom];
		_heli setVariable ["bmkhs_dbgForces", _acc];
	};
};

//A separated blade's centrifugal pull is unopposed
private _imbalance = [0.0, 0.0, 0.0];
if (_separated > 0) then {
    private _pull = _bladeMass * (_bladeRadius * BLADE_CG_FRACTION) * (_omega * _omega);
    {
        if ((_x select 0) == BLADE_SEPARATED) then {
            private _radial = [_rVec, _uVec, _azimuth + (_forEachIndex * 360.0 / _numBlades)] call bmkhs_fnc_mathVectorRotateAroundAxis;
            _imbalance = _imbalance vectorDiff (_radial vectorMultiply _pull);
        };
    } forEach _blades;
    [_heli, _imbalance vectorMultiply _deltaTime, _pos] call bmkhs_fnc_utilAddForce;
    if (BMKHS_FORCES_DEBUG) then {
        private _acc = _heli getVariable "bmkhs_dbgForces";
        _acc pushBack [format ["%1%2 imbalance", ["main","tail"] select (_type == TAIL), _rotorIndex], _imbalance vectorMultiply _deltaTime, _pos vectorDiff _heliCom];
        _heli setVariable ["bmkhs_dbgForces", _acc];
    };
};
[_heli, "bmkhs_rtrImbalance", _rotorIndex, vectorMagnitude _imbalance] call bmkhs_fnc_utilSetArrayVariable;

[_heli, _rotorIndex, _rotorTorque, _gearRatio, _numBlades - _separated, _bladeMass, _bladeRadius, _rotor get "torqueTau", _deltaTime, _destroyed] call bmkhs_fnc_simpleRotorTorque;

if (BMKHS_FM_DEBUG) then {
	[_heli, _pos, _pos vectorAdd _rVec, "red"]     call bmkhs_fnc_debugDrawLine;
	[_heli, _pos, _pos vectorAdd _fVec, "green"]   call bmkhs_fnc_debugDrawLine;
	[_heli, _pos, _pos vectorAdd _uVec, "blue"]    call bmkhs_fnc_debugDrawLine;
};
