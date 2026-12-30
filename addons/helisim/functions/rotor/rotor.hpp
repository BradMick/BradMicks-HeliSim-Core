//Rotor types - what a rotor is
#define MAIN      0
#define TAIL      1
#define PROPELLER 2
#define PROPROTOR 3

#define CCW    0
#define CW     1

//Control schemes - how the controls reach the rotors
#define CONVENTIONAL 0
#define TANDEM       1
#define COAXIAL      2
#define TILTROTOR    3
#define COMPOUND     4

//Rotor positions - where a rotor sits in its control scheme
#define FRONT  0
#define REAR   1
#define LEFT   2
#define RIGHT  3
#define TOP    4
#define BOTTOM 5

#define RTR_DMG_THRESH 0.95

//The BET rotor's ground effect: the hub height over the radius it stops growing at, and the least induced flow it leaves
#define GND_EFF_HEIGHT_MIN 0.6
#define GND_EFF_FLOW_MIN   0.3

//Blade pitch at full collective, deg - every rotor
#define BLADE_PITCH_RANGE 10.0
//Lift coefficient per degree of angle on one blade
#define BLADE_LIFT_SLOPE  0.1
