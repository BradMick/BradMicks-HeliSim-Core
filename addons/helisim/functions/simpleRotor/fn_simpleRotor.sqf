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
private _isMain           = _type == MAIN;
private _dir              = _rotor get "dir";
private _numBlades        = _rotor get "numBlades";
private _gearRatio        = _rotor get "gearRatio";
private _pivot            = _rotor get "pivot";
private _mastLength       = _rotor get "mastLength";
private _rot              = _rotor get "rotation";
private _hingeOffsetRatio = _rotor get "hingeOffsetRatio";
private _bladeRadius      = _rotor get "bladeRadius";
private _bladeChord       = _rotor get "bladeChord";
private _bladeMass        = _rotor get "bladeMass";
private _liftCoefTable    = _rotor get "liftCoefTable";
private _dragCoefTable    = _rotor get "dragCoefTable";
private _reacTqScalar     = _rotor get "reacTqScalar";
private _gndEffValue      = _rotor get "gndEffValue";
private _controlMap       = _rotor get "controlMap";
private _sideForceCorr    = _rotor get "sideForceCorrection";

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

//Cyclic blade pitch, deg - the LCT is longitudinal cyclic, - forward; tandem yaw is lateral cyclic on top of roll's
private _lonCyclic = 0.0;
private _latCyclic = 0.0;
if (_isMain) then {
    _lonCyclic = ([-1, 1, _pitchOutput, _rotor get "lonCyclicMin", _rotor get "lonCyclicMid", _rotor get "lonCyclicMax"] call bmkhs_fnc_mathLinearInterpFromCenter) - _lctOutput;
    _latCyclic = ([-1, 1, _rollOutput,      _rotor get "latCyclicMin", _rotor get "latCyclicMid", _rotor get "latCyclicMax"] call bmkhs_fnc_mathLinearInterpFromCenter)
               + ([-1, 1, _tandemYawOutput, _rotor get "latCyclicMin", _rotor get "latCyclicMid", _rotor get "latCyclicMax"] call bmkhs_fnc_mathLinearInterpFromCenter);
};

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
private _altitude       = _heli getVariable "bmkhs_barAlt";
private _temperature    = _heli getVariable "bmkhs_fat";
private _airDensity     = _heli getVariable "bmkhs_rho";

//Velocity in hub axes - the hub's own: the airframe's turning moves it through the air (the rates are left-handed)
private _velModel    = _heli getVariable "bmkhs_velModelSpace";
private _angVelModel = _heli getVariable "bmkhs_angVelModelSpace";
private _velHub      = _velModel vectorDiff (_angVelModel vectorCrossProduct (_pos vectorDiff _heliCom));
private _velX        = _velHub vectorDotProduct _rVec;
private _velY        = _velHub vectorDotProduct _fVec;
private _velZ        = _velHub vectorDotProduct _uVec;
private _velXY       = vectorMagnitude [_velX, _velY] min VEL_VNE;
if ([_velX]  call bmkhs_fnc_mathIsNan || [_velX]  call bmkhs_fnc_mathIsInf) then { _velX  = 0.0; };
if ([_velY]  call bmkhs_fnc_mathIsNan || [_velY]  call bmkhs_fnc_mathIsInf) then { _velY  = 0.0; };
if ([_velXY] call bmkhs_fnc_mathIsNan || [_velXY] call bmkhs_fnc_mathIsInf) then { _velXY = 0.0; };
if ([_velZ]  call bmkhs_fnc_mathIsNan || [_velZ]  call bmkhs_fnc_mathIsInf) then { _velZ  = 0.0; };

//Rpm, and blade geometry/velocity
private _xmsnRpm        = _heli getVariable "bmkhs_xmsnOutputRpm";
private _rpm            = _xmsnRpm / _gearRatio;
//A destroyed rotor produces nothing
if (_destroyed) then {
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

//A table rotor's lift coefficient - the table's, the four positions' average. Air down through a lifting rotor's disc
//costs angle of attack, taken off the collective at the blade pitch range - more of it the more weight is carried.
//A main rotor has no table: its blades' angle of attack and airfoil give their lift, below
private _liftKey        = _tableKey;
private _gwtLiftScalar  = 1.0;
if (!_isMain && {_type != TAIL} && {_bladeVel_75 > 1.0}) then {
    _liftKey            = _tableKey - ((sqrt _weightRatio) * (deg ((_velZ max 0.0) / _bladeVel_75)) / BLADE_PITCH_RANGE);
    //The blades give less for the collective over the fitted weight and more under it - in with airspeed, so the hover stands
    _gwtLiftScalar      = 1.0 - (([ROTOR_WEIGHT_LIFT_GAIN, ROTOR_WEIGHT_LIFT_LOSS] select (_weightRatio > 1.0)) * (_weightRatio - 1.0) * ((_velXY / VEL_ETL) min 1.0));
};
private _liftCoef       = if (_isMain) then { 0.0 } else { ([_liftCoefTable, _liftKey, _velXY] call bmkhs_fnc_mathLinearInterp2D) * _gwtLiftScalar };
//Axial speed along the thrust actually produced - a tail rotor's reverses with pedal
private _axialVel       = _velZ * ([1.0, -1.0] select (_liftCoef < 0));

//Total torque of the four blade positions
private _viScalarDenom  = linearConversion [-7.62, -19.30, _axialVel, VEL_VRS, VEL_VRS * 0.1, true];
private _rotorTorque    = 0.0;
private _torqueSign     = [1.0, -1.0] select (_dir == CW);

//Induced velocity factor - a table rotor's, at the hub. A lifting table rotor's climb inflow is in the lift key above, so
//only descent and VRS act here; a tail rotor takes both. A main rotor's descent is in its blades' angle of attack
private _viAxial        = if (_type == TAIL) then { _axialVel } else { _axialVel min 0.0 };
private _viScalar       = if (_isMain) then { 1.0 } else { if (_axialVel < -VEL_VRS && _velXY < VEL_ETL) then { 0.0 } else { 1 - (_viAxial / _viScalarDenom) } };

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
//Dynamic pressure on a blade, at 75% radius, times its area
private _bladeDynPressure = 0.5 * _airDensity * _bladeArea * (_bladeVel_75 * _bladeVel_75);

private _dragCoef         = if (_isMain) then { 0.0 } else { [_dragCoefTable, _tableKey, _velXY] call bmkhs_fnc_mathLinearInterp2D };

//A main rotor's blade pitch at 75% radius, deg - the collective's; a snapped PC link flies at the bottom of it
private _airfoilTable  = _rotor get "airfoilTable";
private _collPitch     = 0.0;
private _collPitchLow  = 0.0;
if (_isMain) then {
    _collPitchLow = _rotor get "collectivePitchMin";
    _collPitch    = linearConversion [0.0, 1.0, _tableKey, _collPitchLow, _rotor get "collectivePitchMax", true];
};
//Half the air's density times the blade area the 75% point stands for
private _halfRhoArea   = 0.5 * _airDensity * _bladeRadius * BLADE_SPAN_75 * _bladeChord;

//Ground effect - strongest on the deck, gone by one rotor diameter up
private _heightAgl    = _heli getVariable "bmkhs_radAlt";
private _gndEffLimit  = _bladeRadius * 2.0;
private _gndEffScalar = if (_heightAgl >= _gndEffLimit) then { 1.0 } else {
    1.0 + ((_gndEffValue - 1.0) * (1.0 - ((_heightAgl max 0.0) / _gndEffLimit)))
};
//Tandem fore/aft stick - lift moved from one rotor to the other, the same on every blade
private _tandemLiftCoef = _tandemPitchOutput * (_rotor get "tandemPitchLiftCoef");

//Blade positions, i * 90 deg about the mast: 0 right, 1 aft, 2 left, 3 front, each travelling along its forward axis.
//The air at its 75% point is the hub's and what the airframe's turning adds there, which damps
private _frames = [];
for "_i" from 0 to 3 do {
    private _locR  = [_rVec, _uVec, _i * 90.0] call bmkhs_fnc_mathVectorRotateAroundAxis;
    private _locF  = [_fVec, _uVec, _i * 90.0] call bmkhs_fnc_mathVectorRotateAroundAxis;
    private _point = _pos vectorAdd (_locR vectorMultiply _bladeRad_75);
    private _turn  = _angVelModel vectorCrossProduct (_point vectorDiff _pos);
    private _trav  = _locF vectorMultiply _torqueSign;
    //The blade's spin carried round by the airframe's turning, 1/s2 (NASA TM-78575 eq 1)
    private _gyro  = if (_isMain) then { 2.0 * _omega * (_angVelModel vectorDotProduct (_trav vectorCrossProduct _uVec)) } else { 0.0 };
    _frames pushBack [_locR, _locF, _trav, _point, _velHub vectorDiff _turn, _gyro, _turn];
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

//Which way the wake leaves the disc, in its plane
private _downstream = [0.0, 0.0, 0.0];
private _velInPlane = _velHub vectorDiff (_uVec vectorMultiply _velZ);
private _inPlane    = vectorMagnitude _velInPlane;
if (_inPlane > 0.01) then { _downstream = _velInPlane vectorMultiply (-1.0 / _inPlane); };

//Blade on its hinge - uniform outboard of it
private _hinge   = _hingeOffsetRatio * _bladeRadius;
private _flapS   = _bladeMass * (_bladeRadius - _hinge) / 2.0;
private _flapI   = _bladeMass * ((_bladeRadius - _hinge) ^ 2) / 3.0;
private _flapK   = _flapI * _omega * _omega;
private _flapLb2 = if (_flapI > 0.0) then { 1.0 + (_hinge * _flapS / _flapI) } else { 1.0 };

//The disc lags the mast: it moves from last frame's. Settled, with no rate, on its first frame and in a trim solve
private _trimSolving = _heli getVariable "bmkhs_trimSolving";
private _flapWas     = _rotor get "flapAngles";
private _flapLags    = (_rotor get "flapSettled") && {_deltaTime > 0.0} && {!_trimSolving};
private _flapRates   = {
    params ["_f"];
    if (_flapLags) then { [0, 1, 2] apply { (rad ((_f select _x) - (_flapWas select _x))) / _deltaTime } } else { [0.0, 0.0, 0.0] }
};

//Each blade's flap, lift normal and airflow, for a disc flap state {coning, forward, side} deg, its rate, rad/s, and the
//mean downwash, m/s - heavier at the back of the disc by the wake angle (Padfield eq 3.143-3.145)
private _bladeAirflow = {
    params ["_flap", "_rate", "_viMean"];
    _flap params ["_b0", "_b1c", "_b1s"];
    private _chi   = _velXY atan2 (_viMean + _velZ);
    private _kWake = if (_chi < 90.0) then { tan (_chi / 2.0) } else { 1.0 / (tan (_chi / 2.0)) };
    [0, 1, 2, 3] apply {
        (_frames select _x) params ["_locR", "_locF", "_trav", "", "_air"];
        private _c       = cos (_psi select _x);
        private _s       = sin (_psi select _x);
        private _beta    = _b0 + (_b1c * _c) + (_b1s * _s);
        private _betaDot = (_omega * (rad ((_b1s * _c) - (_b1c * _s)))) + (_rate select 0) + ((_rate select 1) * _c) + ((_rate select 2) * _s);
        private _n       = [_uVec, _locF, _beta] call bmkhs_fnc_mathVectorRotateAroundAxis;
        private _uT      = _bladeVel_75 + ([0.0, _air vectorDotProduct _trav] select _isMain);
        private _viHere  = _viMean * (1.0 + (0.75 * _kWake * (_locR vectorDotProduct _downstream)));
        private _uP      = (_air vectorDotProduct _n) + _viHere + ((_bladeRad_75 - _hinge) * _betaDot);
        [_beta, _n, _uT, _uP]
    }
};

//A main rotor's blades: each one's angle of attack, its blade pitch less its airflow angle, through the airfoil.
//Per position: [flap, lift normal, airflow angle deg, drag N, lift N, lift N before ground effect]
private _bladeLifts = {
    params ["_flap", "_rate", "_viMean"];
    private _airflow = [_flap, _rate, _viMean] call _bladeAirflow;
    [0, 1, 2, 3] apply {
        private _i     = _x;
        (_airflow select _i) params ["_beta", "_n", "_uT", "_uP"];
        private _phi   = _uP atan2 _uT;
        private _q     = _halfRhoArea * ((_uT * _uT) + (_uP * _uP));
        private _pc    = _pcShares select _i;
        ([_airfoilTable, _collPitch + ((_cyclic select _i) * (_cycMults select _i)) - _phi] call bmkhs_fnc_mathLinearInterp) params ["", "_cl", "_cd"];
        private _lift  = _cl * _q * (_liftMults select _i);
        private _drag  = _cd * _q * (((_dragMults select _i) - _pc) max 0.0);
        if (_pc > 0.0) then {
            ([_airfoilTable, _collPitchLow - _phi] call bmkhs_fnc_mathLinearInterp) params ["", "_clPc", "_cdPc"];
            _lift = _lift + (_clPc * _q * _pc);
            _drag = _drag + (_cdPc * _q * _pc);
        };
        private _tandem = _tandemLiftCoef * _bladeDynPressure * (_cycMults select _i);
        [_beta, _n, _phi, _drag, (_lift * _gndEffScalar) + _tandem, _lift]
    }
};

//A table rotor's blades: the table's lift on average, shared by each blade's airspeed and airflow angle.
//Per position: [flap, lift normal, angle off the mean airflow, airspeed share, lift N]
private _tableLifts = {
    params ["_flap", "_rate"];
    private _st      = [_flap, _rate, 0.0] call _bladeAirflow;
    private _phiMean = 0.0;
    private _uT2Mean = 0.0;
    { _phiMean = _phiMean + (((_x select 3) atan2 (_x select 2)) / 4.0); _uT2Mean = _uT2Mean + (((_x select 2) ^ 2) / 4.0) } forEach _st;
    private _base = 0.0;
    private _raw  = [];
    {
        _x params ["", "", "_uT", "_uP"];
        private _phi    = _uP atan2 _uT;
        //What the upflow adds to the lift is the same on all four. The rest goes by each blade's airspeed
        private _cl     = _liftCoef * (_liftMults select _forEachIndex);
        private _clMean = _cl * (_viScalar min 1.0);
        private _clRise = _cl * ((_viScalar - 1.0) max 0.0);
        private _qShare = if (_uT2Mean > 0.0) then { (_uT * _uT) / _uT2Mean } else { 1.0 };
        private _dAlpha = 0.0 - (_phi - _phiMean);
        _base           = _base + (((_clMean + _clRise) * _bladeDynPressure) / 4.0);
        _raw pushBack [(((_clMean + (BLADE_LIFT_SLOPE * _dAlpha)) * _qShare) + _clRise) * _bladeDynPressure, _qShare, _phi - _phiMean];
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

//Downwash - momentum theory on the thrust the blades make (Padfield eq 3.139), solved with that thrust on last frame's disc
private _vi = 0.0;
if (_isMain && {_tipVel > 1.0}) then {
    private _viFor = {
        params ["_thrust"];
        if (_thrust <= 0.0) exitWith { 0.0 };
        private _vh2 = _thrust / (2.0 * _airDensity * _rotorArea);
        private _vh  = sqrt _vh2;
        private _viG = _vh;
        for "_n" from 1 to 30 do {
            private _vt = sqrt ((_velXY * _velXY) + ((_velZ + _viG) * (_velZ + _viG)));
            _viG        = (0.5 * _viG) + (0.5 * (_vh2 / (_vt max 0.5)));
        };
        //Straight down, between the helicopter and windmill states, Young's line (Padfield eq 3.133-3.134); the windmill
        //brake state past it (eq 3.131). It gives way to the forward flight solution by an in-plane speed of one hover downwash
        private _rd = (0.0 - _velZ) / _vh;
        if (_rd <= 0.0) exitWith { _viG };
        private _viY = _vh * (if (_rd <= 1.5) then { 1.0 + _rd } else {
            if (_rd <= 2.0) then { 7.0 - (3.0 * _rd) } else { (_rd / 2.0) - sqrt (((_rd * _rd) / 4.0) - 1.0) }
        });
        private _k = (_velXY / _vh) min 1.0;
        (_viY * (1.0 - _k)) + (_viG * _k)
    };
    _vi = _rotor get "inducedVel";
    for "_n" from 1 to 40 do {
        private _thrust = 0.0;
        { _thrust = _thrust + (_x select 5) } forEach ([_flapWas, [0.0, 0.0, 0.0], _vi] call _bladeLifts);
        private _step = 0.5 * (([_thrust * _bladeScalar] call _viFor) - _vi);
        _vi = _vi + _step;
        if (abs _step < 0.000001) then { break };
    };
    if (!_trimSolving) then { _rotor set ["inducedVel", _vi] };
};

//Flap - the disc's coning and two tilts where each blade's lift moment about its hinge meets its spin pull and the
//airframe's turning, solved every frame from last frame's
private _flap = [0.0, 0.0, 0.0];
private _rate = [0.0, 0.0, 0.0];
if (_isMain && {_omega > 1.0} && {_flapI > 0.0}) then {
    _flap = +_flapWas;
    private _flapResidual = {
        params ["_f"];
        private _fr  = [_f] call _flapRates;
        private _m0  = 0.0;
        private _m1c = 0.0;
        private _m1s = 0.0;
        {
            private _m = ((_x select 4) * (_bladeRad_75 - _hinge)) + ((_flapI + (_hinge * _flapS)) * ((_frames select _forEachIndex) select 5));
            _m0  = _m0  + (_m / 4.0);
            _m1c = _m1c + ((_m * (cos (_psi select _forEachIndex))) / 2.0);
            _m1s = _m1s + ((_m * (sin (_psi select _forEachIndex))) / 2.0);
        } forEach ([_f, _fr, _vi] call _bladeLifts);
        [ (_flapK * _flapLb2 * (rad (_f select 0))) + (_flapS * GRAVITY) - _m0
        , (_flapK * (_flapLb2 - 1.0) * (rad (_f select 1))) + (2.0 * _flapI * _omega * (_fr select 2)) - _m1c
        , (_flapK * (_flapLb2 - 1.0) * (rad (_f select 2))) - (2.0 * _flapI * _omega * (_fr select 1)) - _m1s ]
    };
    //Cramer's rule on J dx = -r0, J's columns the three unknowns
    private _det = { params ["_a", "_b", "_c"];
        ((_a select 0) * (((_b select 1) * (_c select 2)) - ((_b select 2) * (_c select 1))))
      - ((_b select 0) * (((_a select 1) * (_c select 2)) - ((_a select 2) * (_c select 1))))
      + ((_c select 0) * (((_a select 1) * (_b select 2)) - ((_a select 2) * (_b select 1))))
    };
    for "_it" from 1 to 6 do {
        private _r0 = [_flap] call _flapResidual;
        private _j  = [0, 1, 2] apply {
            private _fp = +_flap;
            _fp set [_x, (_fp select _x) + 0.001];
            private _rp = [_fp] call _flapResidual;
            [0, 1, 2] apply { ((_rp select _x) - (_r0 select _x)) / 0.001 }
        };
        _j params ["_c0", "_c1", "_c2"];
        private _d = [_c0, _c1, _c2] call _det;
        if (abs _d < 1e-9) then { break };
        private _rhs = _r0 apply { 0.0 - _x };
        private _dx  = [[_rhs, _c1, _c2] call _det, [_c0, _rhs, _c2] call _det, [_c0, _c1, _rhs] call _det] apply { ((_x / _d) max -5.0) min 5.0 };
        _flap = [0, 1, 2] apply { (_flap select _x) + (_dx select _x) };
        if ((selectMax (_dx apply { abs _x })) < 0.0001) then { break };
    };
    if ((_flap findIf { [_x] call bmkhs_fnc_mathIsNan || [_x] call bmkhs_fnc_mathIsInf }) > -1) then { _flap = [0.0, 0.0, 0.0] };
    _rate = [_flap] call _flapRates;
    //A trim solve leaves the disc as it found it
    if (!_trimSolving) then {
        _rotor set ["flapAngles", _flap];
        _rotor set ["flapSettled", true];
    };
};
private _stations = if (_isMain) then { [_flap, _rate, _vi] call _bladeLifts } else { [_flap, _rate] call _tableLifts };

private _rotorThrust = 0.0;
for "_i" from 0 to 3 do {
    (_frames select _i) params ["_locR", "_locF", "_trav", "_bladeDragPos", "", "_gyro"];
    //A main rotor's 4th is its drag, N; a table rotor's its airspeed share
    (_stations select _i) params ["_beta", "_n", "_phi", "_dragOrShare", "_lift"];
    //Build the blade and thrust position, flapped about its hinge
    private _bladeDir          = [_locR, _locF, _beta] call bmkhs_fnc_mathVectorRotateAroundAxis;
    private _hingePos          = _pos vectorAdd (_locR vectorMultiply _hinge);
    private _blade             = _hingePos vectorAdd (_bladeDir vectorMultiply (_bladeRadius - _hinge));
    private _bladeThrustPos    = _hingePos vectorAdd (_bladeDir vectorMultiply (_bladeRad_75 - _hinge));

    //Lift across the blade's own airflow
    private _liftDir         = (_n vectorMultiply (cos _phi)) vectorDiff (_trav vectorMultiply (sin _phi));
    private _bladeLiftVector = _liftDir vectorMultiply (_lift * _bladeScalar * _deltaTime);
    _rotorThrust             = _rotorThrust + (_lift * _bladeScalar);
    private _bladeDragVector = [0.0, 0.0, 0.0];
    if (_isMain) then {
        //Drag along the blade's own airflow: its part along the travel brakes the rotor, blade by blade
        _rotorTorque     = _rotorTorque + (_dragOrShare * (cos _phi) * _bladeRad_75 * _bladeScalar);
        _bladeLiftVector = _bladeLiftVector vectorDiff (_n vectorMultiply (_dragOrShare * (sin _phi) * _bladeScalar * _deltaTime));
        //The part along the travel in the mast's plane, at the blade's 75% point about the mast: the rotor's torque
        //reaches the airframe about the mast, whatever the disc's tilt
        _bladeDragVector = _trav vectorMultiply (-_dragOrShare * (cos _phi) * _bladeScalar * _deltaTime * _reacTqScalar);
    } else {
        //Total rotor torque - the table's drag brakes the rotor
        private _bladeDrag = _dragCoef * _bladeDynPressure * (_dragMults select _i) * _bladeScalar;
        _rotorTorque       = _rotorTorque + (_bladeDrag * _bladeRad_75);
        //Build the drag vector - in the mast's plane, at the blade's 75% point about the mast
        _bladeDragVector   = _locF vectorMultiply (-_bladeDrag * _dragOrShare * _deltaTime * _torqueSign * _reacTqScalar);
    };

    //Thrust acts at the thrust position, drag at the drag position
    [_heli, _bladeLiftVector, _bladeThrustPos] call bmkhs_fnc_utilAddForce;
    [_heli, _bladeDragVector, _bladeDragPos] call bmkhs_fnc_utilAddForce;

    //Only the blade's pull at its hinge reaches the hub: the share of its lift that turns the blade itself does not.
    //A couple about the blade's flap axis, no net force
    private _hubCouple = [0.0, 0.0, 0.0];
    if (_isMain) then {
        private _c      = cos (_psi select _i);
        private _s      = sin (_psi select _i);
        private _moving = (((2.0 * _omega * (_rate select 2)) - (_omega * _omega * (rad (_flap select 1)))) * _c)
                        - (((2.0 * _omega * (_rate select 1)) + (_omega * _omega * (rad (_flap select 2)))) * _s);
        private _pull   = _lift - (_flapS * _moving) + ((_flapS + (_hinge * _bladeMass)) * _gyro);
        _hubCouple      = _uVec vectorMultiply (((_hinge * _pull) - (_bladeRad_75 * _lift)) * _bladeScalar * _deltaTime);
        [_heli, _hubCouple, _pos vectorAdd _locR] call bmkhs_fnc_utilAddForce;
        [_heli, _hubCouple vectorMultiply -1.0, _pos] call bmkhs_fnc_utilAddForce;
    };

    if (BMKHS_FM_DEBUG) then {
        [_heli, _pos, _blade, "white"] call bmkhs_fnc_debugDrawLine;
        [_heli, _bladeThrustPos, _bladeThrustPos vectorAdd (_bladeLiftVector vectorMultiply (1.0 / 100.0)), "green"] call bmkhs_fnc_debugDrawLine;
        [_heli, _bladeDragPos, _bladeDragPos vectorAdd (_bladeDragVector vectorMultiply (1.0 / 100.0)), "red"] call bmkhs_fnc_debugDrawLine;
		[_heli, _bladeThrustPos,   0.5, "red"] call bmkhs_fnc_debugDrawCross;
	};

	if (BMKHS_FORCES_DEBUG) then {
		private _acc  = _heli getVariable "bmkhs_dbgForces";
		private _name = format ["%1%2 blade %3", ["main","tail"] select (_type == TAIL), _rotorIndex, _i];
		_acc pushBack [_name, _bladeLiftVector, _bladeThrustPos vectorDiff _heliCom];
		_acc pushBack [_name, _bladeDragVector, _bladeDragPos vectorDiff _heliCom];
		if (_isMain) then {
			_acc pushBack [_name, _hubCouple, (_pos vectorAdd _locR) vectorDiff _heliCom];
			_acc pushBack [_name, _hubCouple vectorMultiply -1.0, _pos vectorDiff _heliCom];
		};
		_heli setVariable ["bmkhs_dbgForces", _acc];
	};
};

//A main rotor's induced torque, the whole disc's: thrust times the downwash and the air down through the disc, over the
//rotor speed (momentum power, Padfield ch 3). Air up through the disc past the downwash drives the rotor
if (_isMain && {_omega > 1.0}) then {
    private _rawThrust = 0.0;
    private _discNorm  = [0.0, 0.0, 0.0];
    {
        _rawThrust = _rawThrust + ((_x select 5) * _bladeScalar);
        _discNorm  = _discNorm vectorAdd (_x select 1);
    } forEach _stations;
    private _throughDisc = _velHub vectorDotProduct (vectorNormalized _discNorm);
    _rotorTorque = _rotorTorque + ((_rawThrust * (_vi + _throughDisc)) / _omega);
};

[_heli, "bmkhs_rtrThrust", _rotorIndex, _rotorThrust] call bmkhs_fnc_utilSetArrayVariable;

//The pack's side force correction - a fraction of the thrust by airspeed, to the retreating side. A force only:
//no torque, it pushes without rolling the aircraft
if (_sideForceCorr isNotEqualTo []) then {
    private _sideForce = (_rVec vectorMultiply ([-1.0, 1.0] select (_dir == CW)))
                         vectorMultiply ((([_sideForceCorr, _velXY] call bmkhs_fnc_mathLinearInterp) select 1) * _rotorThrust * _deltaTime);
    [_heli, _sideForce, _pos, false] call bmkhs_fnc_utilAddForce;
    if (BMKHS_FORCES_DEBUG) then {
        private _acc = _heli getVariable "bmkhs_dbgForces";
        _acc pushBack [format ["%1%2 side force", ["main","tail"] select (_type == TAIL), _rotorIndex], _sideForce, [0, 0, 0]];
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
