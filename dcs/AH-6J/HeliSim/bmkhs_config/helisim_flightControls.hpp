/////////////////////////////////////////////////////////////////////////////////////////////
// Flight Controls //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//From the OH-6A pack (4c55c4d); the gains are scaled for this aircraft.
//TODO(OH6A): pidAutoPedalNtt is still the Bo 105's (the EC665 Tiger's). The pitch, roll and yaw rate command
//rows are the Bo 105's, scaled.
    inputLagValue     = 0.95;

/////////////////////////////////////////////////////////////////////////////////////////////
// Hydraulic boost //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The OH-6A has no SAS, no holds and no FMC - boosted controls only. While boost is on
//(bmkhs_hydBoostOn, default true) and the gate holds, every axis skips the inputLagValue lag.
//No systems (useSystems = 0), so nothing gates it.
    class HydraulicBoost {
        gate[] = {};
    };

    //A held key and full mouse travel ask the rotors' pitchRate, rollRate and yawRate, a tap a quarter of it: helisim_simpleRotor.hpp

    //Keyboard rate command, sized to this aircraft's control authority: control per deg/s of rate error
    //Scaled 2026-12-28 by the old rate over the new, 75 over 90 in pitch, 0.8333, and 80 over 100 in roll, 0.8000. Yaw as flown in Arma 2026-12-28: the tail did not move. Pitch and roll NOT FLOWN.
    pidRateCommandPitch[] = {0.03684, 0.1842, 0.0003684, 1.0};
    pidRateCommandRoll[]  = {0.01717, 0.08584, 0.0001717, 1.0};
    pidRateCommandYaw[]   = {0.0104, 0.02599, 0.000104, 1.0};

    //Auto-pedal
    //The foot moves with the collective: {pedal per unit of collective, against the main rotor's torque, kt it has faded out by}.
    //  The OGE hover at 3,000 lb, 0.599 left on 0.618, trim6.py 2026-12-28; 20 kt as flown 2026-12-27. Flown in Arma 2026-12-28.
    autoPedalCollective[] = {0.97, 20};
    pidAutoPedalHdg[]   = {0.02079, 0.005198, 0.02079, 1.0000};
    pidAutoPedalNtt[]   = {0.01559, 0.004158, 0.002599, 18.750};
    //loopbench.py, 2026-12-15: damps the yaw, does not center the ball. Flown 2026-12-15 21:11.
    //The limit covers level flight's most, 0.25 left at 130 kt.
    pidAutoPedalAero[]  = {0.1138, 0.01897, 0.01138, 0.4000};
