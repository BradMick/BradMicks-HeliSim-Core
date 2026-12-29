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

//Blade pitch at full collective, deg - every rotor, for flap back
#define BLADE_PITCH_RANGE 10.0
#define ROTOR_TILT_LOADED_SHARE 0.7   //share of the stick's tilt taken back at the blades as the rotor loads past 1 g: with all of it aft stick sags in a pull, with none it runs away
