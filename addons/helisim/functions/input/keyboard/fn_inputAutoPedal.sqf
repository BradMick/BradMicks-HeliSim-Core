/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputAutoPedal

Description:
    Auto pedal - an input assist that works the pedals for the pilot, like a pilot's feet.

    Four regimes, selected by hysteresis:
        TAXI (on the wheels) - under the hover gate, hold HEADING as the hover does, against the
                               torque as the collective comes up, so the aircraft rolls straight
                               on a castoring tail wheel; above it, the nose on the direction of
                               travel. Stopped with the collective down the feet rest at neutral.
                               In and out on the squat switch.
        HDG  (hover)        - hold HEADING (deg); the ball is meaningless without airflow
        NTT  (accel, <50ft) - NOSE-TO-TAIL: drive the ground track's angle off the nose to zero
        AERO (>50ft AGL)    - AERODYNAMIC: drive lateral accel (beta_g) to zero, ball centred;
                              on Core's rigid body the row's kd is pedal per deg/s of yaw rate

    The foot moves at a pilot's pace - brisk for a nudge, faster the further it has to go, a
    full stroke in about a second - and stops on the pedal without overshooting. It is the
    pedal: off the wheels a held pedal asks for a rate of yaw (bmkhs_fnc_inputRateCommand) and
    the foot strokes toward the pedal that gives it; on the wheels it strokes toward the
    pilot's pedal, scaled by weight on wheels. On release it strokes toward the loop's - in the
    hover and on the wheels, the pedal that stops the yaw, then the heading hold on the heading
    the turn stopped on. An analog pedal springing back faster than a foot moves is a release,
    the same as a key.

    The foot works the primary pedal. Settled with the pedal released, its position becomes the
    yaw trim, so another crew member takes the controls without a jump.

    On the wheels the pilot's pedal is scaled by weight on wheels - reduced at static load for
    steady pedal turns, full by the time the squat strut unloads - so a rolling takeoff or
    landing hands the pedal over across the stroke, not at the switch.

Parameters:
    _heli           - The helicopter [Object].
    _deltaTime      - Frame time [Number].
    _pedalLeftRight - Pilot's pedal [Number].

Returns:
    The pedal - the foot's, over the yaw trim [Number].

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\suspension\suspension.hpp"

params ["_heli", "_deltaTime", "_pedalLeftRight"];

private _pidAutoPedalHdg  = _heli getVariable "bmkhs_pid_autoPedalHdg";
private _pidAutoPedalNtt  = _heli getVariable "bmkhs_pid_autoPedalNtt";
private _pidAutoPedalAero = _heli getVariable "bmkhs_pid_autoPedalAero";
private _pidAutoPedalTaxi = _heli getVariable "bmkhs_pid_autoPedalTaxi";
private _pidAutoPedalTaxiHdg = _heli getVariable "bmkhs_pid_autoPedalTaxiHdg";

private _hdgOut     = 0.0;
private _nttOut     = 0.0;
private _aeroOut    = 0.0;
private _taxiOut    = 0.0;
private _curHdg     = getDir _heli;
private _desiredHdg = _heli getVariable "bmkhs_autoPedalHdg";

//Use the RAW radar altitude - the displayed one is rounded to 10ft above 50ft.
private _radAltRaw = (_heli getVariable "bmkhs_radAlt") * METERS_TO_FEET;

//FORWARD speed, not ground speed - a sideways hover drift is not the aircraft leaving the hover.
private _velFwd = (_heli getVariable "bmkhs_velModelSpaceNoWind") select 1;

//Regime, with hysteresis so the boundary cannot chatter. Only the active PID runs;
//the idle ones are held reset so nothing winds up while contributing nothing.
private _regime = _heli getVariable "bmkhs_autoPedalRegime";
//TAXI <-> the air, on the squat switch. Weight on wheels needs wheels; a skid aircraft never taxis.
//Off the wheels it lands in the regime the speed says - HDG from a hover lift-off, NTT from a roll.
private _wheels   = (_heli getVariable "bmkhs_numWheels") > 0 || {_heli getVariable "bmkhs_hasArmaWheels"};
private _onGround = [_heli] call bmkhs_fnc_stateOnGround;
private _onWheels = _wheels && _onGround;
if (_regime != "taxi" && _onWheels) then {
    _regime = "taxi";
    [_pidAutoPedalHdg]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalNtt]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalAero] call bmkhs_fnc_pidReset;
};
if (_regime == "taxi" && !_onWheels) then {
    _regime = ["hdg", "ntt"] select (_velFwd >= AUTOPEDAL_NTT_SPD);
    [_pidAutoPedalTaxi]    call bmkhs_fnc_pidReset;
    [_pidAutoPedalTaxiHdg] call bmkhs_fnc_pidReset;
};
//The hover gate and the regime switch are the SAME threshold, or nothing works in between.
if (_regime == "hdg" && _velFwd >= AUTOPEDAL_NTT_SPD) then {
    _regime = "ntt";
    [_pidAutoPedalHdg] call bmkhs_fnc_pidReset;
};
if (_regime in ["ntt", "aero"] && _velFwd < AUTOPEDAL_NTT_SPD) then {
    _regime = "hdg";
    [_pidAutoPedalNtt]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalAero] call bmkhs_fnc_pidReset;
};
//NTT <-> AERO - ball only when high AND fast
private _gsKts = (_heli getVariable "bmkhs_gndSpeed") * MPS_TO_KNOTS;
if (_regime == "ntt" && {_radAltRaw > AUTOPEDAL_AERO_IN_FT && _gsKts > AUTOPEDAL_AERO_IN_KTS}) then {
    _regime = "aero";
    [_pidAutoPedalNtt] call bmkhs_fnc_pidReset;
};
if (_regime == "aero" && {_radAltRaw < AUTOPEDAL_AERO_OUT_FT || _gsKts < AUTOPEDAL_AERO_OUT_KTS}) then {
    _regime = "ntt";
    [_pidAutoPedalAero] call bmkhs_fnc_pidReset;
};
_heli setVariable ["bmkhs_autoPedalRegime", _regime];

private _yawRate = deg ((_heli getVariable "bmkhs_angVelModelSpace") select 2);
private _ftYaw   = _heli getVariable "bmkhs_forceTrimPosYaw";
private _pos     = _heli getVariable "bmkhs_autoPedalPos";
private _trim    = _heli getVariable "bmkhs_autoPedalTrim";

//Pilot authority by weight on wheels: the squat strut's compression as a fraction of its sag,
//1 at static load, 0 as the wheel lifts, so the scale is continuous through the switch.
private _authority = 1.0;
if (_wheels) then {
    private _wheelList   = _heli getVariable "bmkhs_wheels";
    private _compression = _heli getVariable "bmkhs_wheelCompression";
    private _wow         = _heli getVariable "bmkhs_wheelWow";
    //The squat-switch wheel, or the most loaded wheel when none is named
    private _frac = 0.0;
    {
        if (_wow < 0 || {_forEachIndex == _wow}) then {
            _frac = _frac max ((_compression select _forEachIndex) / (_x get "sag"));
        };
    } forEach _wheelList;
    //Arma's wheels: the weight share
    if (_heli getVariable "bmkhs_hasArmaWheels") then { _frac = _heli getVariable "bmkhs_wheelWeightShare" };
    _frac      = _frac min 1.0;
    _authority = 1.0 - (1.0 - AUTOPEDAL_TAXI_AUTHORITY) * _frac;
};
_pedalLeftRight = _pedalLeftRight * _authority;

//On the pedals - unless the pedal is springing back faster than a foot moves
private _pedalIn    = "bmkhs_" + bmkhs_pedalScheme + "Pedal";
private _raw        = abs ((_heli getVariable (_pedalIn + "RightOut")) - (_heli getVariable (_pedalIn + "LeftOut")));
private _rawPrev    = _heli getVariable "bmkhs_autoPedalRawPrev";
private _sprungPrev = _heli getVariable "bmkhs_autoPedalSprung";
private _onPedals   = _raw > 0.01;
private _sprung     = _onPedals && _sprungPrev;
if (_onPedals) then {
    if (_raw > _rawPrev) then { _sprung = false };                                      //pushing again
    if (_rawPrev - _raw > AUTOPEDAL_FOOT_RATE_MAX * _deltaTime) then { _sprung = true }; //spring, not a foot
};
_heli setVariable ["bmkhs_autoPedalRawPrev", _raw];
_heli setVariable ["bmkhs_autoPedalSprung", _sprung];
private _engaged    = _onPedals && !_sprung;
private _wasEngaged = _rawPrev > 0.01 && !_sprungPrev;

//Stopped on the wheels with the collective down, the feet rest at neutral
private _taxiRest = _regime == "taxi"
    && {(_heli getVariable "bmkhs_gndSpeed") < AUTOPEDAL_TAXI_SPD}
    && {(_heli getVariable "bmkhs_collectiveOutput") <= SUSP_SLEEP_COLLECTIVE};

//The setpoint tracks the aircraft while the pilot is on the pedals, at any speed above the hover
//gate - there the slip channels own the axis - and while the feet rest. Otherwise the heading holds.
if (_engaged || _velFwd > AUTOPEDAL_NTT_SPD || _taxiRest) then {
    _desiredHdg = getDir _heli;
    _heli setVariable ["bmkhs_autoPedalHdg", _desiredHdg];
    _heli setVariable ["bmkhs_autoPedalHdgSet", !_engaged];   //slowing into the hover holds at once
    _heli setVariable ["bmkhs_autoPedalEaseTime", 0.0];
    //The pedal before the turn: the foot, until the press is underway - the foot moves during it
    if (!_sprung && {!_onPedals || !_wasEngaged}) then {
        _trim = _pos;
        _heli setVariable ["bmkhs_autoPedalTrim", _trim];
    };
} else {
    if !(_heli getVariable "bmkhs_autoPedalHdgSet") then {
        //Released, the foot is easing the turn to a stop
        private _feel    = [_trim - AUTOPEDAL_FEEL * _yawRate, -1.0, 1.0] call BIS_fnc_clamp;
        private _slow    = abs _yawRate < AUTOPEDAL_HDG_SETTLE_DPS;
        private _arrived = abs (_pos - _feel) < AUTOPEDAL_FOOT_ARRIVED;
        private _easing  = (_heli getVariable "bmkhs_autoPedalEaseTime") + _deltaTime;
        _heli setVariable ["bmkhs_autoPedalEaseTime", _easing];
        //Hold where the turn stopped. In the hover: the yaw stopped, or the foot on the pedal it was
        //easing to. On the wheels it takes both - at the release of a tap the yaw has not built yet,
        //and a foot that arrives early is on a pedal the yaw has not answered. A turn that pedal has
        //not stopped by AUTOPEDAL_TAXI_STOP_TIME is held where it is, and the loop stops it.
        private _stopped = if (_regime == "taxi") then {
            (_slow && _arrived) || {_easing > AUTOPEDAL_TAXI_STOP_TIME}
        } else {
            _slow || _arrived
        };
        if (_stopped) then {
            _desiredHdg = getDir _heli;
            _heli setVariable ["bmkhs_autoPedalHdg", _desiredHdg];
            _heli setVariable ["bmkhs_autoPedalHdgSet", true];
        };
    };
};

//ERROR SIGNS ARE VETTED - do not unify them. Heading is (actual - desired); the slip channels
//are negated, because a heading error and a lateral acceleration need opposite pedal sense.
private _betaG   = _heli getVariable "bmkhs_aero_beta_g";     // g,   + = accel right

//Nose-to-tail is the FLIGHT PATH on the nose - the ground track, not the airflow. The tail
//follows the nose past obstacles, and an aircraft that settles in moves straight onto its gear
//instead of sideways into a dynamic rollover. Air sideslip would crab it into a crosswind.
//Same sense as beta_deg (+ = moving right of the nose), so calm air is unchanged.
(_heli getVariable "bmkhs_velModelSpaceNoWind") params ["_gndVelX", "_gndVelY"];
private _gndVelXY = vectorMagnitude [_gndVelX, _gndVelY, 0.0];
private _trackDeg = if (_gndVelXY > 0.0) then { asin (_gndVelX / _gndVelXY) } else { 0.0 };

private _hdgError  = [_curHdg - _desiredHdg] call CBA_fnc_simplifyAngle180;
private _nttError  = 0.0 - _trackDeg;
//On Core's rigid body the nose is free and the ball follows the sideslip: right pedal moves it positive
private _aeroError = (0.0 - _betaG) * ([1.0, -1.0] select (_heli getVariable "bmkhs_useCoreRigidBody"));

//PILOT DEADBAND. Subtracting the band rather than zeroing inside it keeps the response
//continuous - the correction just starts from zero once the error is worth correcting.
//The slip channels only. A heading has none: inside a band nothing straightens the aircraft -
//on a castoring tail wheel least of all - and it wanders from one edge to the other.
if (abs _aeroError <= AUTOPEDAL_AERO_DEADBAND_G) then {
    _aeroError = 0.0;
} else {
    _aeroError = _aeroError - (AUTOPEDAL_AERO_DEADBAND_G * ([1, -1] select (_aeroError < 0)));
};
if (abs _nttError <= AUTOPEDAL_NTT_DEADBAND_DEG) then {
    _nttError = 0.0;
} else {
    _nttError = _nttError - (AUTOPEDAL_NTT_DEADBAND_DEG * ([1, -1] select (_nttError < 0)));
};

//Hand-off: a loop fresh from reset starts from the pedal the foot holds - nothing moves at the switch
private _takeOver = {
    params ["_pid", "_err"];
    if !("prevError" in _pid) then {
        private _ki = _pid get "ki";
        private _i  = if (_ki == 0) then { 0.0 } else { (_pos - (_pid get "kp") * _err) / _ki };
        _pid set ["integral", [_i, -(_pid get "ki_clamp"), _pid get "ki_clamp"] call BIS_fnc_clamp];
        _pid set ["prevError", _err];
    };
};

//Only the active regime's PID runs.
switch (_regime) do {
    case "hdg": {
        if (_heli getVariable "bmkhs_autoPedalHdgSet") then {
            [_pidAutoPedalHdg, -_hdgError] call _takeOver;
            _hdgOut = [_pidAutoPedalHdg, _deltaTime, 0.0, _hdgError] call bmkhs_fnc_pidRun;
            _hdgOut = [_hdgOut, -1.0, 1.0] call BIS_fnc_clamp;
        } else {
            //Ease toward the pedal that stops the yaw - settles where the yaw stops
            _hdgOut = [_trim - AUTOPEDAL_FEEL * _yawRate, -1.0, 1.0] call BIS_fnc_clamp;
        };
    };
    case "ntt": {
        [_pidAutoPedalNtt, -_nttError] call _takeOver;
        _nttOut = [_pidAutoPedalNtt, _deltaTime, 0.0, _nttError] call bmkhs_fnc_pidRun;
        _nttOut = [_nttOut, -1.0, 1.0] call BIS_fnc_clamp;
    };
    case "aero": {
        [_pidAutoPedalAero, -_aeroError] call _takeOver;
        _aeroOut = [_pidAutoPedalAero, _deltaTime, 0.0, _aeroError] call bmkhs_fnc_pidRun;
        //On Core's rigid body the row's kd damps the yaw, as the heading rows' does: off the ball's rate, onto
        //the yaw rate. There the ball answers the pedal late and the wrong way first; the yaw rate at once.
        if (_heli getVariable "bmkhs_useCoreRigidBody") then {
            _aeroOut = _aeroOut - (_pidAutoPedalAero get "kd") * ((_pidAutoPedalAero get "derivFilt") + _yawRate);
        };
        _aeroOut = [_aeroOut, -1.0, 1.0] call BIS_fnc_clamp;
    };
    case "taxi": {
        if (_velFwd > AUTOPEDAL_NTT_SPD) then {
            //A takeoff or landing roll: the nose on the direction of travel
            [_pidAutoPedalTaxiHdg] call bmkhs_fnc_pidReset;
            [_pidAutoPedalTaxi, -_nttError] call _takeOver;
            _taxiOut = [_pidAutoPedalTaxi, _deltaTime, 0.0, _nttError] call bmkhs_fnc_pidRun;
            _taxiOut = [_taxiOut, -1.0, 1.0] call BIS_fnc_clamp;
        } else {
            [_pidAutoPedalTaxi] call bmkhs_fnc_pidReset;
            if (_taxiRest) then {
                //Resting, the loop waits reset so it starts from the foot when the hold begins
                [_pidAutoPedalTaxiHdg] call bmkhs_fnc_pidReset;
            } else {
                if (_heli getVariable "bmkhs_autoPedalHdgSet") then {
                    [_pidAutoPedalTaxiHdg, -_hdgError] call _takeOver;
                    _taxiOut = [_pidAutoPedalTaxiHdg, _deltaTime, 0.0, _hdgError] call bmkhs_fnc_pidRun;
                    _taxiOut = [_taxiOut, -1.0, 1.0] call BIS_fnc_clamp;
                } else {
                    //Ease toward the pedal that stops the yaw, as in the hover
                    _taxiOut = [_trim - AUTOPEDAL_FEEL * _yawRate, -1.0, 1.0] call BIS_fnc_clamp;
                };
            };
        };
    };
};

//Only one regime is ever active, so its output IS the pedal.
private _yawOutput = _hdgOut + _nttOut + _aeroOut + _taxiOut;

//The foot strokes toward the pilot's pedal while a key is held, the loop's pedal once released:
//faster the further it has to go, between a nudge and a full stroke, and it stops on the pedal.
private _target = [_yawOutput, _pedalLeftRight] select _engaged;
//Off the wheels a held pedal asks for a rate of yaw. A press begun on the wheels stays a pedal.
private _asksRate = _engaged && {_regime != "taxi"} && {_pedalLeftRight != 0.0} && {(_heli getVariable "bmkhs_rateCommandYawOn") || !_wasEngaged};
if (_asksRate) then {
    //The rate command releases under its deadband; the foot is on the pedal
    private _key = ((abs _pedalLeftRight) max RATECMD_DEADBAND) * ([1, -1] select (_pedalLeftRight < 0.0));
    private _out = [_heli, _deltaTime, "Yaw", _key, bmkhs_pedalScheme == "kbGamepad", _yawRate, -_curHdg, _onGround] call bmkhs_fnc_inputRateCommand;
    _target = [_trim + _out, -1.0, 1.0] call BIS_fnc_clamp;
} else {
    _heli setVariable ["bmkhs_rateCommandYawOn",   false];
    _heli setVariable ["bmkhs_rateCommandYawHeld", 0.0];
};
if (_engaged) then {
    [_pidAutoPedalHdg]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalNtt]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalAero] call bmkhs_fnc_pidReset;
    [_pidAutoPedalTaxi] call bmkhs_fnc_pidReset;
    [_pidAutoPedalTaxiHdg] call bmkhs_fnc_pidReset;
};
private _toGo = _target - _pos;
private _rate = [AUTOPEDAL_FOOT_RATE_PER * abs _toGo, AUTOPEDAL_FOOT_RATE_MIN, AUTOPEDAL_FOOT_RATE_MAX] call BIS_fnc_clamp;
_pos = _pos + (((_rate * _deltaTime) min abs _toGo) * ([1, -1] select (_toGo < 0.0)));
_heli setVariable ["bmkhs_autoPedalPos", _pos];

//Trim - where a centred pedal rests, so another crew member takes the controls without a jump
private _settled = _heli getVariable "bmkhs_rateCommandYawSettled";
_settled = [0.0, _settled + _deltaTime] select (!_engaged && {!_onGround} && {abs _yawRate < RATECMD_TRIM_RATE});
if (_heli getVariable "bmkhs_fmcTrimOn") then {
    //Neutral on the ground
    if (_onGround) then { _ftYaw = [_ftYaw, 0.0, _deltaTime, RATECMD_TRIM_TIME] call bmkhs_fnc_utilSmooth };
    //Settled with the pedal released: the foot's pedal becomes the trim
    if (_settled > RATECMD_TRIM_TIME && {abs (_pos - _ftYaw) > RATECMD_DEADBAND}) then {
        _ftYaw   = _pos;
        _settled = 0.0;
    };
    _heli setVariable ["bmkhs_forceTrimPosYaw", _ftYaw];
};
_heli setVariable ["bmkhs_rateCommandYawSettled", _settled];

//The foot's pedal over the trim - the reverse of bmkhs_fnc_inputGetInterp
private _span = [1.0 + _ftYaw, 1.0 - _ftYaw] select (_pos > _ftYaw);
if (_span > 0.0) then { (_pos - _ftYaw) / _span } else { 0.0 }
