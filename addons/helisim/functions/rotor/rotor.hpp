//Rotor types - what a rotor is
#define MAIN      0
#define TAIL      1

#define CCW    0
#define CW     1

#define RTR_DMG_THRESH 0.95

//The BET rotor's ground effect: the hub height over the radius it stops growing at, and the least induced flow it leaves
#define GND_EFF_HEIGHT_MIN 0.6
#define GND_EFF_FLOW_MIN   0.3

//The induced power over the ideal the elements do not have by themselves, in the hover (rotorInducedLossSolver): the vortices off the tips and the
//uneven wake. With the elements' own it is 13% of the power, Bramwell 2.5 and Seddon 3.6 having 10 to 15
#define INDUCED_LOSS        0.21

//Dynamic stall (rotorDynamicStallSolver), for every rotor: the delay's factor, Gormont's for a 15% thick section
//(NREL/TP-442-4822, equation 3.17), the Mach it is at, how much of it goes for each 1.0 of Mach past that, the share of it a falling angle has,
//and the angles, deg, it fades out between
#define STALL_DELAY         1.94
#define STALL_DELAY_MACH    0.3
#define STALL_DELAY_FALL    1.94
#define STALL_DELAY_FALLING 0.5
#define STALL_DELAY_FADE    40.0
#define STALL_DELAY_GONE    60.0

//A fin in a tail rotor's air (rotorFinBlockageSolver), for every tail rotor: the push it takes for its area over the disc's, and the airspeed, kt,
//it is gone by
#define FIN_BLOCKAGE        0.75
#define FIN_BLOCKAGE_GONE   30.0

//Yawed flow (rotorYawedFlowSolver), for every rotor: the angle from no lift, deg, simple sweep theory holds to, the most of its own that can
//be, and the least of the air that counts as across the blade
#define YAWED_STALL         15.0
#define YAWED_EDGE_MAX      120.0
#define YAWED_COS_MIN       0.4

