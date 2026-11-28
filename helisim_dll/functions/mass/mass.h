#ifndef BMKHS_HELISIM_DLL_MASS_H
#define BMKHS_HELISIM_DLL_MASS_H

namespace bmkhs {

struct Heli;

//The aircraft's weight and balance
struct Mass {
    double gwt = 0.0;       //gross weight, kg
    double cg = 0.0;        //centre of gravity along the aircraft's forward axis, m
};

void massUpdate(Heli& heli);
void massGiven(Heli& heli);

}

#endif
