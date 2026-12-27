/* ----------------------------------------------------------------------------
Function: bmkhs_fnc_stateVariables

Description:
    Initialises the derived aircraft state - velocities, accelerations and the
    aerodynamic values computed from them.

Parameters:
    _heli   - The helicopter to get information from [Unit].
    _config - The aircraft's HeliSim config [Config].

Returns:
    Nothing
---------------------------------------------------------------------------- */
params ["_heli", "_config"];

_heli setVariable ["bmkhs_previousTime",        0.0];
_heli setVariable ["bmkhs_deltaTime",           0.0];
//The steps Core works a frame in
_heli setVariable ["bmkhs_frameSteps",          1];
_heli setVariable ["bmkhs_stepStart",           0.0];     //s into the frame this step starts
_heli setVariable ["bmkhs_stepStale",           false];   //Arma did not give the attitude Core wrote back in the same frame
_heli setVariable ["bmkhs_gndSpeed",            0.0];
_heli setVariable ["bmkhs_vel2D",               0.0];
_heli setVariable ["bmkhs_vel3D",               0.0];
_heli setVariable ["bmkhs_velWindModelSpace",   [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_velModelSpace",       [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_velModelSpaceNoWind", [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_velWorldSpace",       [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_velWorldSpaceNoWind", [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_velWorldSpaceNoWind_prev", [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_velClimb",            0.0];
//Smoothed copies of the velocities - display only
_heli setVariable ["bmkhs_velModelSpaceNoWindFiltered", [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_velWorldSpaceNoWindFiltered", [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_velWorldSpaceFiltered",       [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_angVelModelSpace",    [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_angAccModelSpace",    [0.0,0.0,0.0]];

_heli setVariable ["bmkhs_worldAccel",        [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_ballTerms",         [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_bodyAccel",         [0.0,0.0,0.0]];
_heli setVariable ["bmkhs_loadFactor",        [0.0,0.0,1.0]];
_heli setVariable ["bmkhs_rtrRpm",            0.0];

//Smoothed worldAccel - slip ball only.
_heli setVariable ["bmkhs_worldAccelFiltered", [0.0,0.0,0.0]];

_heli setVariable ["bmkhs_velX_prev",         0.0];
_heli setVariable ["bmkhs_accelX",            0.0];

_heli setVariable ["bmkhs_velY_prev",         0.0];
_heli setVariable ["bmkhs_accelY",            0.0];

_heli setVariable ["bmkhs_velZ_prev",         0.0];
_heli setVariable ["bmkhs_accelZ",            0.0];

//Aerodynamic state
_heli setVariable ["bmkhs_aero_beta_deg",      0.0];
_heli setVariable ["bmkhs_aero_beta_g",        0.0];
_heli setVariable ["bmkhs_aero_beta_g_prev",   0.0];   //EGI low-pass filter state for the skid/slip (beta_g)

_heli setVariable ["bmkhs_radAlt",             0.0];

//Spawned in the air with nobody aboard - bmkhs_fnc_corePlaceEmpty. Done goes to every machine, so a new owner does not repeat it
[_heli, "bmkhs_placeEmptyDone", false, true] call bmkhs_fnc_utilSeed;
_heli setVariable ["bmkhs_placeEmptyHeld",     []];
