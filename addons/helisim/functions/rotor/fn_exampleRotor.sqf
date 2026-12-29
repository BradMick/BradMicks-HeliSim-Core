
//[AoA deg, CL, CD]
private _airfoilTable = [
     [   -180,       0,    0.02]
   , [   -135,     0.9,     1.1]
   , [    -90,       0,    1.85]
   , [ -19.25, -0.9652, 0.08741]
   , [  -17.5, -1.0954, 0.04857]
   , [ -15.75, -1.1647, 0.02577]
   , [    -10, -0.6121, 0.01214]
   , [     -5, -0.0678, 0.00889]
   , [      0,  0.4799, 0.00817]
   , [      5,  1.0296, 0.00899]
   , [     10,  1.4191, 0.01546]
   , [  15.75,  1.6028, 0.04913]
   , [   17.5,   1.587, 0.07067]
   , [     19,   1.555, 0.09291]
   , [     90,       0,    1.85]
   , [    135,    -0.9,     1.1]
   , [    180,       0,    0.02]
];

private _collective  = 0.660882;
private _cyclicPitch = 0.902201;
private _cyclicRoll  = -0.062297;
private _pedalYaw    = 0;

private _psi         = 0;
private _airDensity  = 1.225;

private _rotorRpm               = 292;
private _rotorNumBlades         = 4;
private _rotorGearRatio         = 72.291;

private _bladeRadius            = 7.315;
private _bladeChord             = 0.533;

private _bladeRootAngle         = 5.0;
private _bladeTwistAngle        = -9.0;
private _bladeThetaAngle        = [1.0, 19.0];
private _bladePitchFeatherAngle = [-10.0, 20.0];
private _bladeRollFeatherAngle  = [-10.5,  7.0];

// Math
private _radius_75    = _bladeRadius     * 0.75;
private _theta_75     = _bladeTwistAngle * 0.75;

private _pitchFeather = [-1, 1, _cyclicPitch, _bladePitchFeatherAngle # 0, 0.0, _bladePitchFeatherAngle # 1] call bmkhs_fnc_mathLinearInterpFromCenter;
private _rollFeather  = [-1, 1, _cyclicRoll,  _bladeRollFeatherAngle  # 0, 0.0, _bladeRollFeatherAngle  # 1] call bmkhs_fnc_mathLinearInterpFromCenter;
private _theta        = _bladeRootAngle + _bladeThetaAngle # 0 + (_bladeThetaAngle # 1 - _bladeThetaAngle #0) * _collective
                      + _theta_75
				      + _pitchFeather * (sin _psi)
				      + _rollFeather  * (cos _psi);

private _omega        = (_rotorRpm / 60) * (2 * pi);

private _V_fwd        = 46.2996;
private _V_climb	  = 0;
private _V_tip        = _omega * _bladeRadius;
private _v_75	      = _omega * _radius_75;
private _v            = (_V_tip * _V_tip) / 3.0;

private _area         = _bladeRadius * _bladeChord;
private _sweptArea    = (pi * _bladeRadius^2) / _rotorNumBlades;

//Blade lift for a lift coefficient of 1, N, and the same over 2 rho A of the blade's share of the disc
private _u            = _V_fwd * (sin _psi);
private _liftPerCl    = 0.5 * _airDensity * (_v + (_V_tip * _u) + _u^2) * _area;
private _k            = _liftPerCl / (2 * _airDensity * _sweptArea);

//Induced velocity, m/s: Newton steps on vi * sqrt (V^2 + (Vc + vi)^2) = T / (2 rho A), the lift's own fall with vi in the slope
private _slope        = _k * 5.73 / _v_75;    //lift slope, 0.1 per deg
private _vi           = 5.0;
private _aoa          = 0.0;
private _liftCoef     = 0.0;
private _dragCoef     = 0.0;

for "_i" from 1 to 8 do {
    private _s = _V_climb + _vi;
    private _w = (sqrt (_V_fwd^2 + _s^2)) max 1.0;
    _aoa       = _theta - (_s atan2 _v_75);
    ([_airfoilTable, _aoa] call bmkhs_fnc_mathLinearInterp) params ["", "_cl", "_cd"];
    _liftCoef  = _cl;
    _dragCoef  = _cd;
    _vi        = _vi - ((_vi * _w) - (_k * _liftCoef)) / (_w + (_vi * _s / _w) + _slope);
};
private _inflowAngle  = (_V_climb + _vi) atan2 _v_75;
private _lift         = _liftPerCl * _liftCoef;
private _drag         = _liftPerCl * _dragCoef;

//One blade's thrust along the mast, N, and torque about it, Nm - both act at the 75% radius point
private _thrust       = (_lift * (cos _inflowAngle)) - (_drag * (sin _inflowAngle));
private _torque       = ((_lift * (sin _inflowAngle)) + (_drag * (cos _inflowAngle))) * _radius_75;

//To compare with the spreadsheet
[["theta", _theta], ["aoa", _aoa], ["cl", _liftCoef], ["vi", _vi], ["inflow", _inflowAngle], ["lift", _lift], ["drag", _drag], ["thrust", _thrust], ["torque", _torque],
 ["rotorThrust", _thrust * _rotorNumBlades], ["rotorTorque", _torque * _rotorNumBlades]]
