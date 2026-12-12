#ifndef BMKHS_HELISIM_DLL_UTIL_H
#define BMKHS_HELISIM_DLL_UTIL_H

#include "functions/config/config.h"
#include "functions/math/math.h"

#include <string>

namespace bmkhs {

struct Heli;

void utilAddForce(Heli& heli, const Vec3& force, const Vec3& point, bool applyTorque = true);
void utilConfigError(Heli& heli, const std::string& msg);
bool utilGateOpen(const Heli& heli, const ConfigArray& gate);

double utilSmooth(double previous, double now, double deltaTime, double time);
Vec3 utilSmooth(const Vec3& previous, const Vec3& now, double deltaTime, double time);

}

#endif
