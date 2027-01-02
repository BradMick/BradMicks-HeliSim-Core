/////////////////////////////////////////////////////////////////////////////////////////////
// Flight Controls //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
// Mechanical controls //////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
    class MechanicalControls {
        lagCyclic = 0.0;    //s
        lagPedals = 0.0;
    };

    //A held key and full mouse travel ask the rotors' pitchRate, rollRate and yawRate, a tap a quarter of it: helisim_rotor.hpp

    //Keyboard rate command, sized to this aircraft's control authority: control per deg/s of rate error
    pidRateCommandPitch[] = {0.025, 0.015, 0.0001, 1.0};
    pidRateCommandRoll[]  = {0.025, 0.01, 0.0001, 1.0};
    pidRateCommandYaw[]   = {0.0154, 0.0193, 0.000154, 1.0};

    //Auto-pedal
    //The foot moves with the collective: {pedal per unit of collective, against the main rotor's torque, kt it has faded out by, pedal at flat pitch, + right}.
    autoPedalCollective[] = {1.67, 20, 0.724};
    pidAutoPedalHdg[]   = {0.0216, 0.0054, 0.0216, 1.0000};
    pidAutoPedalNtt[]   = {0.0231, 0.00616, 0.0089, 18.750};
    pidAutoPedalAero[]  = {0.18, 0.03, 0.018, 0.6500};
