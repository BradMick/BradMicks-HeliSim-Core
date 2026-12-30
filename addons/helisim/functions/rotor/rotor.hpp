//Rotor types - what a rotor is
#define MAIN      0
#define TAIL      1

#define CCW    0
#define CW     1

#define RTR_DMG_THRESH 0.95

//The BET rotor's ground effect: the hub height over the radius it stops growing at, and the least induced flow it leaves
#define GND_EFF_HEIGHT_MIN 0.6
#define GND_EFF_FLOW_MIN   0.3

//Lift coefficient per radian of angle on one blade, before its Mach
#define BLADE_LIFT_SLOPE   5.73
