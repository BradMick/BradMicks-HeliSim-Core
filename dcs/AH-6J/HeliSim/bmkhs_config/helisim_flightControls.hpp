/////////////////////////////////////////////////////////////////////////////////////////////
// Flight Controls //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//TODO(AH6J): the OH-6A pack's values (4c55c4d), as is.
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

    //Keyboard and mouse rates, deg/s: {tap, held}. Held is three quarters of the least full control gives in pitch and roll,
    //60 / 64 from the hover to 130 kt; the pedals well under what the stop gives. NOT FLOWN.
    rateCommandPitch[] = {15, 45};
    rateCommandRoll[]  = {15, 48};
    rateCommandYaw[]   = {15, 45};    //auto pedal

    //Keyboard rate command, sized to this aircraft's control authority: control per deg/s of rate error
    //Pitch and roll sized to 75 deg/s at full stick, 2026-12-26; yaw as flown 2026-12-25 on a tail as strong in the hover; Aero x0.73, the pedals being stronger at speed. NOT FLOWN.
    pidRateCommandPitch[] = {0.03723, 0.1861, 0.0003723, 1.0};
    pidRateCommandRoll[]  = {0.02154, 0.1077, 0.0002154, 1.0};
    pidRateCommandYaw[]   = {0.0100, 0.0250, 0.00010, 1.0};

    //Auto-pedal
    //The foot moves with the collective: {pedal per unit of collective, against the main rotor's torque, kt it has faded out by}.
    //  The OGE hover at 3,000 lb, 0.575 left on 0.618, trim6.py 2026-12-26; 20 kt is the OH-6A's. NOT FLOWN.
    autoPedalCollective[] = {0.93, 20};
    pidAutoPedalHdg[]   = {0.0200, 0.0050, 0.0200, 1.0000};
    pidAutoPedalNtt[]   = {0.0150, 0.0040, 0.0025, 18.750};
    //loopbench.py, 2026-12-15: damps the yaw, does not center the ball. Flown 2026-12-15 21:11.
    //The limit covers level flight's most, 0.25 left at 130 kt.
    pidAutoPedalAero[]  = {0.1095, 0.01825, 0.01095, 0.4000};
