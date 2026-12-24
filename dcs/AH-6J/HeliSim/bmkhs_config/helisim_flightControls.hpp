/////////////////////////////////////////////////////////////////////////////////////////////
// Flight Controls //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//TODO(OH6A): pidAutoPedalNtt is still the Bo 105's (the EC665 Tiger's). The pitch, roll and yaw rate command
//rows are the Bo 105's, scaled.
    inputLagValue     = 0.95;
    //Auto taxi pitch floor
    autoTaxiPitchFloor = -5.0;    //deg

/////////////////////////////////////////////////////////////////////////////////////////////
// Hydraulic boost //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The OH-6A has no SAS, no holds and no FMC - boosted controls only. While boost is on
//(bmkhs_hydBoostOn, default true) and the gate holds, every axis skips the inputLagValue lag.
//No systems (useSystems = 0), so nothing gates it.
    class HydraulicBoost {
        gate[] = {};
    };

    //Keyboard and mouse rates, deg/s: {tap, held}. Held is three quarters of what full control gives, 80 / 100 / 60.
    rateCommandPitch[] = {15, 60};
    rateCommandRoll[]  = {15, 75};
    rateCommandYaw[]   = {15, 45};    //auto pedal

    //Keyboard rate command, sized to this aircraft's control authority: control per deg/s of rate error
    //2026-12-15, for the 80 / 100 / 60 deg/s tables: pitch and roll x 1.15, old over new power; yaw x 0.5, between
    //the hover and cruise. Flown 2026-12-15 21:11. Checked against the refit after it: no row needed to change.
    pidRateCommandPitch[] = {0.0345, 0.1725, 0.000345, 1.0};
    pidRateCommandRoll[]  = {0.01725, 0.08625, 0.0001725, 1.0};
    pidRateCommandYaw[]   = {0.0100, 0.0250, 0.00010, 1.0};

    //Auto-pedal
    //Pedal at lift-off, + right, fed in as the skids get light. The thrust flown 2026-12-16 at -0.15, 1,088 kg, worked
    //out on the tail rows of 2026-12-24. NOT FLOWN.
    autoPedalLiftoff    = -0.69;
    pidAutoPedalHdg[]   = {0.0200, 0.0050, 0.0200, 1.0000};
    pidAutoPedalNtt[]   = {0.0150, 0.0040, 0.0025, 18.750};
    //loopbench.py on the 60 deg/s tail, 2026-12-15: damps the yaw, does not center the ball. Flown 2026-12-15 21:11.
    //The limit covers level flight's most, 0.25 left at 130 kt.
    pidAutoPedalAero[]  = {0.1500, 0.0250, 0.0150, 0.4000};
