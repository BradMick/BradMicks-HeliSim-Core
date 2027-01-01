/////////////////////////////////////////////////////////////////////////////////////////////
// Flight Controls //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
// Mechanical controls //////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
    class MechanicalControls {
        lagCyclic = 0.05;    //s
        lagPedals = 0.15;
    };

    //A held key and full mouse travel ask the rotors' pitchRate, rollRate and yawRate, a tap a quarter of it: helisim_rotor.hpp

    //Keyboard rate command, sized to this aircraft's control authority: control per deg/s of rate error
    pidRateCommandPitch[] = {0.025, 0.015, 0.0001, 1.0};
    pidRateCommandRoll[]  = {0.025, 0.01, 0.0001, 1.0};
    pidRateCommandYaw[]   = {0.0104, 0.013, 0.000104, 1.0};

    //Auto-pedal
    //The foot moves with the collective: {pedal per unit of collective, against the main rotor's torque, kt it has faded out by}.
    autoPedalCollective[] = {0.849, 20};
    pidAutoPedalHdg[]   = {0.008316, 0.002079, 0.008316, 1.0000};
    pidAutoPedalNtt[]   = {0.01559, 0.004158, 0.006, 18.750};
    pidAutoPedalAero[]  = {0.1138, 0.01897, 0.01138, 0.6500};
