//G-stress fatigue - Core's, the same for every aircraft
#ifndef BMKHS_HELISIM_GSTRESS_HPP
#define BMKHS_HELISIM_GSTRESS_HPP

//Each limit passed adds (g - limit) / divisor per second
#define GSTRESS_LIMITS_VALUES   3.5, 4.0, 4.5, 5.0, 6.0
#define GSTRESS_DIVISORS_VALUES 40.0, 30.0, 20.0, 10.0, 5.0
#define GSTRESS_G_CAP           7.0

//Rate multiplier by fatigue - the steps replace each other
#define GSTRESS_PROGRESS_STEPS_VALUES 0.25, 0.50, 0.75
#define GSTRESS_PROGRESS_MULT_VALUES  1.5, 2.0, 3.0

//Failure chance per unit of fatigue gained
#define GSTRESS_EVENT_SCALE     4.0

#define BLADE_OK                0
#define BLADE_OUT_OF_TRACK      1
#define BLADE_TIP_CAP           2
#define BLADE_PC_LINK           3
#define BLADE_SEPARATED         4

#define BLADE_TRACK_STEP        0.04
#define BLADE_TIP_CAP_TRACK     0.08
#define BLADE_TIP_CAP_LIFT      0.95
#define BLADE_CG_FRACTION       0.5

//Rotor imbalance the transmission mounts take, N, and the damage per N.s past it
#define GSTRESS_MOUNT_RATING    50000.0
#define GSTRESS_MOUNT_DIVISOR   200000.0
//Chance per unit of that damage that another blade lets go
#define GSTRESS_SHED_SCALE      0.5

//Held on the tailRotor hitpoint so a repair shows as a drop - above fn_repair's 0.0001 margin
#define GSTRESS_REPAIR_MARK     0.001

//What the names (lower case) of the wings each lost part takes with it start with, so verticalFinUpper goes
//with the fin - end plates sit on the horizontal tail
#define GSTRESS_WINGS_STABILATOR_VALUES "stabilator", "horizontalstabilizer", "leftverticalfin", "rightverticalfin"
#define GSTRESS_WINGS_FIN_VALUES        "verticalfin"

//Fatigue at which the tail structure fails
#define GSTRESS_STAB_FAIL       0.60
#define GSTRESS_FIN_FAIL        0.75
#define GSTRESS_BOOM_FAIL       0.90

//CG shift forward, m - the boom's is the total
#define GSTRESS_CG_BOOM         3.00
#define GSTRESS_CG_FIN          0.10
#define GSTRESS_CG_STAB         0.05

//The lists above, as each language writes one - an SQF array, or a C++ initialiser for the DLL
#ifdef __cplusplus
#define GSTRESS_LIMITS           {GSTRESS_LIMITS_VALUES}
#define GSTRESS_DIVISORS         {GSTRESS_DIVISORS_VALUES}
#define GSTRESS_PROGRESS_STEPS   {GSTRESS_PROGRESS_STEPS_VALUES}
#define GSTRESS_PROGRESS_MULT    {GSTRESS_PROGRESS_MULT_VALUES}
#define GSTRESS_WINGS_STABILATOR {GSTRESS_WINGS_STABILATOR_VALUES}
#define GSTRESS_WINGS_FIN        {GSTRESS_WINGS_FIN_VALUES}
#else
#define GSTRESS_LIMITS           [GSTRESS_LIMITS_VALUES]
#define GSTRESS_DIVISORS         [GSTRESS_DIVISORS_VALUES]
#define GSTRESS_PROGRESS_STEPS   [GSTRESS_PROGRESS_STEPS_VALUES]
#define GSTRESS_PROGRESS_MULT    [GSTRESS_PROGRESS_MULT_VALUES]
#define GSTRESS_WINGS_STABILATOR [GSTRESS_WINGS_STABILATOR_VALUES]
#define GSTRESS_WINGS_FIN        [GSTRESS_WINGS_FIN_VALUES]
#endif

#endif
