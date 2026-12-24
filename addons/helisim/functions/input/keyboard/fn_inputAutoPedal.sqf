/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_inputAutoPedal

Description:
    Auto pedal - an input assist that works the pedals for the pilot, like a pilot's feet.

    Four regimes, selected by hysteresis:
        TAXI (on the wheels) - the air's loops: under the hover gate, hold HEADING as the hover
                               does, against the torque as the collective comes up, so the
                               aircraft rolls straight on a castoring tail wheel; above it, the
                               nose on the direction of travel, as nose-to-tail does. In and out
                               on the squat switch.
        HDG  (hover)        - hold HEADING (deg); the ball is meaningless without airflow
        NTT  (accel, <50ft) - NOSE-TO-TAIL: drive the ground track's angle off the nose to zero
        AERO (>50ft AGL)    - AERODYNAMIC: drive lateral accel (beta_g) to zero, ball centred;
                              on Core's rigid body the row's kd is pedal per deg/s of yaw rate

    The foot moves at a pilot's pace - brisk for a nudge, faster the further it has to go, a
    full stroke in about a second - and stops on the pedal without overshooting. It is the
    pedal: a held pedal asks for a rate of yaw (bmkhs_fnc_inputRateCommand) and the foot
    strokes toward the pedal that gives it - in the hover a rate that builds from nothing at
    RATECMD_EASE_YAW, as a pilot eases a pedal in. On release it strokes toward the loop's - in the
    hover and on the wheels, the pedal that stops the yaw, then the heading hold on the heading
    the turn stopped on: in the hover once the yaw is under AUTOPEDAL_HDG_SETTLE_DPS or the foot
    is on that pedal; on the wheels once both, or AUTOPEDAL_TAXI_STOP_TIME after the release. An
    analog pedal springing back faster than a foot moves is a release, the same as a key.

    The foot works the primary pedal. Settled with the pedal released, its position becomes the
    yaw trim, so another crew member takes the controls without a jump, and the pedal that holds
    the heading: turns are made from it, and in the hover the hold starts on it.

    In the hover a key's tap moves the heading held by AUTOPEDAL_TAP_DEG; held past
    AUTOPEDAL_TAP_TIME it is a turn.

    The collective feeds the pedal forward, the pack's autoPedalCollective[]: the foot moves with the
    lever, against the main rotor's torque, so the nose is not waited for. It fades out as the aircraft
    accelerates, to nothing at the row's speed, and washes back in as it slows to the hover, the lever
    moving or not. The loops carry the rest of the pedal.

    On skids nothing holds a heading: the foot is on the collective's pedal, neutral at flat pitch.

    On the wheels a held pedal asks one steady rate, the pack's autoPedalTaxiRate, with no tap - a
    pilot taxis on one smooth rate of turn. Held through lift-off it is a rolling takeoff, as the forward
    key's: the rate command blends it from that rate into the air's by AUTOTAXI_BLEND_FT, until
    then or the wheels. Lifting off with no pedal held, the air's rates.

    On the wheels the foot works harder and faster - AUTOPEDAL_TAXI_FOOT_GAIN at static load, by
    weight on wheels: its loops, its ease and its pace. There the pedal turns the aircraft about a
    third as hard as in the hover, and a castoring tail wheel leaves it none of the yaw damping the
    airframe has in the air.

Parameters:
    _heli           - The helicopter [Object].
    _deltaTime      - Frame time [Number].
    _pedalLeftRight - Pilot's pedal [Number].
    _climbShare     - Climbing out of a rolling takeoff, a held key's share of its rate, by height [Number].

Returns:
    The foot's pedal, as bmkhs_fnc_inputGetInterp takes it: the share of the travel from the
    yaw trim to the stop on its side, -1..1 [Number].

Author:
    BradMick
---------------------------------------------------------------------------- */
#include "\bmkhs_helisim\functions\core\core.hpp"
#include "\bmkhs_helisim\functions\rotor\rotor.hpp"

params ["_heli", "_deltaTime", "_pedalLeftRight", "_climbShare"];

private _pidAutoPedalHdg  = _heli getVariable "bmkhs_pid_autoPedalHdg";
private _pidAutoPedalNtt  = _heli getVariable "bmkhs_pid_autoPedalNtt";
private _pidAutoPedalAero = _heli getVariable "bmkhs_pid_autoPedalAero";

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
private _wheels   = (_heli getVariable "bmkhs_numWheels") > 0;
private _onGround = [_heli] call bmkhs_fnc_stateOnGround;
private _onWheels = _wheels && _onGround;
//Leaving the wheels with a pedal held is a rolling takeoff, until AUTOTAXI_BLEND_FT or the wheels
private _climb = !_onWheels && {_radAltRaw < AUTOTAXI_BLEND_FT}
    && {(_heli getVariable "bmkhs_autoPedalClimb") || {_regime == "taxi" && {abs _pedalLeftRight >= RATECMD_DEADBAND}}};
_heli setVariable ["bmkhs_autoPedalClimb", _climb];
if (_regime != "taxi" && _onWheels) then {
    _regime = "taxi";
    [_pidAutoPedalHdg]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalNtt]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalAero] call bmkhs_fnc_pidReset;
};
if (_regime == "taxi" && !_onWheels) then {
    _regime = ["hdg", "ntt"] select (_velFwd >= AUTOPEDAL_NTT_SPD);
    [_pidAutoPedalHdg] call bmkhs_fnc_pidReset;
    [_pidAutoPedalNtt] call bmkhs_fnc_pidReset;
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

//On skids nothing holds a heading
private _onSkids = _onGround && {!_wheels} && {_regime == "hdg"};

//The collective's pedal, + right: against the main rotor's torque, fading out with forward speed
(_heli getVariable "bmkhs_autoPedalCollective") params ["_feedGain", "_feedSpd"];
private _feed = 0.0;
if (_feedGain != 0.0 && {_feedSpd > 0.0}) then {
    private _rotors = _heli getVariable "bmkhs_simpleRotors";
    private _main   = _rotors findIf {(_x get "type") != TAIL};
    private _side   = [-1.0, 1.0] select (_main > -1 && {((_rotors select _main) get "dir") == CW});
    _feed = _side * _feedGain * (_heli getVariable "bmkhs_collectiveOutput") * linearConversion [0.0, _feedSpd, _velFwd, 1.0, 0.0, true];
    _feed = [_feed, -1.0, 1.0] call BIS_fnc_clamp;
};
//What it has moved since the last frame: nothing when the feet have just taken the pedals
private _feedMove = if (_onWheels) then { 0.0 } else { _feed - (_heli getVariable ["bmkhs_autoPedalFeed", _feed]) };
_heli setVariable ["bmkhs_autoPedalFeed", _feed];

private _yawRate = deg ((_heli getVariable "bmkhs_angVelModelSpace") select 2);
private _ftYaw   = _heli getVariable "bmkhs_forceTrimPosYaw";
private _pos     = _heli getVariable "bmkhs_autoPedalPos";
//The pedal that holds the heading and the one the running loop carries move with it
private _trim    = [(_heli getVariable "bmkhs_autoPedalTrim") + _feedMove, -1.0, 1.0] call BIS_fnc_clamp;
_heli setVariable ["bmkhs_autoPedalTrim", _trim];
{
    private _ki = _x get "ki";
    if ("prevError" in _x && {_ki != 0}) then {
        _x set ["integral", [(_x get "integral") + _feedMove / _ki, -(_x get "ki_clamp"), _x get "ki_clamp"] call BIS_fnc_clamp];
    };
} forEach [_pidAutoPedalHdg, _pidAutoPedalNtt, _pidAutoPedalAero];

//The foot's gain, by weight on wheels: the squat strut's compression as a fraction of its sag,
//1 at static load, 0 as the wheel lifts, so the gain is continuous through the switch.
private _footGain = 1.0;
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
    _frac     = _frac min 1.0;
    _footGain = 1.0 + (AUTOPEDAL_TAXI_FOOT_GAIN - 1.0) * _frac;
};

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

//A key's tap in the hover: the hold keeps the foot, and the heading it holds moves
private _keyTimePrev = _heli getVariable "bmkhs_autoPedalKeyTime";
private _keyTime     = [0.0, _keyTimePrev + _deltaTime] select _engaged;
_heli setVariable ["bmkhs_autoPedalKeyTime", _keyTime];
if (_engaged && {_keyTime <= AUTOPEDAL_TAP_TIME} && {bmkhs_pedalScheme == "kbGamepad"} && {_regime == "hdg"} && {!_onGround} && {_pedalLeftRight != 0.0}) then {
    _engaged = false;
    if (_keyTimePrev == 0.0) then {
        private _tapDeg = AUTOPEDAL_TAP_DEG * ([1, -1] select (_pedalLeftRight < 0.0));
        _heli setVariable ["bmkhs_autoPedalTapDeg", (_heli getVariable "bmkhs_autoPedalTapDeg") + _tapDeg];
    };
};

//The setpoint tracks the aircraft while the pilot is on the pedals, on skids, and at any speed above the
//hover gate - there the slip channels own the axis. Otherwise the heading holds.
if (_engaged || {_onSkids} || {_velFwd > AUTOPEDAL_NTT_SPD}) then {
    _desiredHdg = getDir _heli;
    _heli setVariable ["bmkhs_autoPedalHdg", _desiredHdg];
    _heli setVariable ["bmkhs_autoPedalHdgSet", !_engaged && !_onSkids];   //slowing into the hover holds at once
    _heli setVariable ["bmkhs_autoPedalEaseTime", 0.0];
    _heli setVariable ["bmkhs_autoPedalTapDeg", 0.0];
    //The pedal that holds the heading: off the pedals the foot's; on the wheels the foot's as a press starts; on
    //skids the collective's. In the air a press leaves it - the settled foot sets it below
    if (_onSkids || {!_sprung && {!_onPedals || {!_wasEngaged && _onGround}}}) then {
        _trim = [_pos, _feed] select _onSkids;
        _heli setVariable ["bmkhs_autoPedalTrim", _trim];
    };
} else {
    if !(_heli getVariable "bmkhs_autoPedalHdgSet") then {
        //Released, the foot is easing the turn to a stop
        private _feel    = [_trim - AUTOPEDAL_FEEL * _footGain * _yawRate, -1.0, 1.0] call BIS_fnc_clamp;
        private _slow    = abs _yawRate < AUTOPEDAL_HDG_SETTLE_DPS;
        private _arrived = abs (_pos - _feel) < AUTOPEDAL_FOOT_ARRIVED;
        private _easing  = (_heli getVariable "bmkhs_autoPedalEaseTime") + _deltaTime;
        _heli setVariable ["bmkhs_autoPedalEaseTime", _easing];
        //Hold where the turn stopped. In the hover: the yaw stopped, or the foot on the pedal it was easing to.
        //On the wheels both - or a turn that pedal has not stopped by AUTOPEDAL_TAXI_STOP_TIME is held where it is.
        private _stopped = if (_onWheels) then {
            (_slow && _arrived) || _easing > AUTOPEDAL_TAXI_STOP_TIME
        } else {
            _slow || _arrived
        };
        if (_stopped) then {
            _desiredHdg = getDir _heli;
            _heli setVariable ["bmkhs_autoPedalHdg", _desiredHdg];
            _heli setVariable ["bmkhs_autoPedalHdgSet", true];
            //In the hover the hold starts on the trim, its derivative on the turn still going
            if (!_onWheels) then {
                private _ki = _pidAutoPedalHdg get "ki";
                private _i  = if (_ki == 0) then { 0.0 } else { _trim / _ki };
                _pidAutoPedalHdg set ["integral", [_i, -(_pidAutoPedalHdg get "ki_clamp"), _pidAutoPedalHdg get "ki_clamp"] call BIS_fnc_clamp];
                _pidAutoPedalHdg set ["prevError", 0.0];
                _pidAutoPedalHdg set ["derivFilt", -_yawRate];
            };
        };
    };
    //The taps, once there is a heading to move
    private _tapDeg = _heli getVariable "bmkhs_autoPedalTapDeg";
    if (_tapDeg != 0.0 && {_heli getVariable "bmkhs_autoPedalHdgSet"}) then {
        _desiredHdg = (_desiredHdg + _tapDeg + 360.0) mod 360.0;
        _heli setVariable ["bmkhs_autoPedalHdg", _desiredHdg];
        _heli setVariable ["bmkhs_autoPedalTapDeg", 0.0];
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
//On the wheels the loops work harder by the foot's gain; in the air it is 1
_hdgError = _hdgError * _footGain;
_nttError = _nttError * _footGain;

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
            _hdgOut = [_trim - AUTOPEDAL_FEEL * _footGain * _yawRate, -1.0, 1.0] call BIS_fnc_clamp;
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
        //The air's loops
        if (_velFwd > AUTOPEDAL_NTT_SPD) then {
            //A takeoff or landing roll: the nose on the direction of travel
            [_pidAutoPedalHdg] call bmkhs_fnc_pidReset;
            [_pidAutoPedalNtt, -_nttError] call _takeOver;
            _taxiOut = [_pidAutoPedalNtt, _deltaTime, 0.0, _nttError] call bmkhs_fnc_pidRun;
            _taxiOut = [_taxiOut, -1.0, 1.0] call BIS_fnc_clamp;
        } else {
            [_pidAutoPedalNtt] call bmkhs_fnc_pidReset;
            if (_heli getVariable "bmkhs_autoPedalHdgSet") then {
                [_pidAutoPedalHdg, -_hdgError] call _takeOver;
                _taxiOut = [_pidAutoPedalHdg, _deltaTime, 0.0, _hdgError] call bmkhs_fnc_pidRun;
                _taxiOut = [_taxiOut, -1.0, 1.0] call BIS_fnc_clamp;
            } else {
                //Ease toward the pedal that stops the yaw, as in the hover
                _taxiOut = [_trim - AUTOPEDAL_FEEL * _footGain * _yawRate, -1.0, 1.0] call BIS_fnc_clamp;
            };
        };
    };
};

//Only one regime is ever active, so its output IS the pedal.
private _yawOutput = _hdgOut + _nttOut + _aeroOut + _taxiOut;

//The foot strokes toward the pilot's pedal while a key is held, the loop's pedal once released:
//faster the further it has to go, between a nudge and a full stroke - quicker on the wheels by the
//foot's gain - and it stops on the pedal.
private _target = [_yawOutput, _pedalLeftRight] select _engaged;
//A held pedal asks for a rate of yaw
private _asksRate = _engaged && {_pedalLeftRight != 0.0};
if (_asksRate) then {
    //The rate command releases under its deadband; the foot is on the pedal
    private _key   = ((abs _pedalLeftRight) max RATECMD_DEADBAND) * ([1, -1] select (_pedalLeftRight < 0.0));
    //On the wheels the pedal is all the taxi rate; climbing out of a rolling takeoff it blends into the air's
    private _share = [[1.0, _climbShare] select _climb, 0.0] select _onWheels;
    //In the hover the turn eases in, as a pilot's foot does
    private _ease  = [0.0, RATECMD_EASE_YAW] select (_regime == "hdg");
    //A key held past a tap is as far along as if it had eased in from the press
    private _start = _key * _ease * _keyTimePrev;
    private _out   = [_heli, _deltaTime, "Yaw", _key, bmkhs_pedalScheme == "kbGamepad", _yawRate, -_curHdg, _onGround, _share, _key * (_heli getVariable "bmkhs_autoPedalTaxiRate"), _ease, _start] call bmkhs_fnc_inputRateCommand;
    _target = [_trim + _out, -1.0, 1.0] call BIS_fnc_clamp;
} else {
    _heli setVariable ["bmkhs_rateCommandYawOn",   false];
    _heli setVariable ["bmkhs_rateCommandYawHeld", 0.0];
};
if (_engaged) then {
    [_pidAutoPedalHdg]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalNtt]  call bmkhs_fnc_pidReset;
    [_pidAutoPedalAero] call bmkhs_fnc_pidReset;
};
private _toGo = _target - _pos;
private _rate = _footGain * ([AUTOPEDAL_FOOT_RATE_PER * abs _toGo, AUTOPEDAL_FOOT_RATE_MIN, AUTOPEDAL_FOOT_RATE_MAX] call BIS_fnc_clamp);
_pos = _pos + (((_rate * _deltaTime) min abs _toGo) * ([1, -1] select (_toGo < 0.0)));
_heli setVariable ["bmkhs_autoPedalPos", _pos];

//Trim - where a centred pedal rests, so another crew member takes the controls without a jump
private _settled = _heli getVariable "bmkhs_rateCommandYawSettled";
_settled = [0.0, _settled + _deltaTime] select (!_engaged && {!_onGround} && {abs _yawRate < RATECMD_TRIM_RATE});
//Settled, the foot holds the heading
if (_settled > RATECMD_TRIM_TIME) then { _heli setVariable ["bmkhs_autoPedalTrim", _pos] };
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

//The foot's pedal as a share of the travel left on its side of the trim - the reverse of bmkhs_fnc_inputGetInterp
private _over   = _pos - _ftYaw;
private _travel = [1.0 - _ftYaw, 1.0 + _ftYaw] select (_over < 0.0);
if (_travel > 0.0) then { _over / _travel } else { 0.0 }
