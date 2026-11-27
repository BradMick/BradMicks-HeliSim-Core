#ifndef BMKHS_HELISIM_DLL_ENVIRONMENT_H
#define BMKHS_HELISIM_DLL_ENVIRONMENT_H

#include "functions/math/math.h"

namespace bmkhs {

struct Heli;

//The air a helicopter is in, and the wind and gust on it. environmentVariables seeds it.
struct Environment {
    double barAlt = 0.0;            //pressure altitude, ft
    double fat = 0.0;               //free air temperature, deg C
    double pressure = 0.0;          //hPa
    double dewPoint = 0.0;          //deg C - absolute zero in dry air
    double rho = 0.0;               //kg/m3
    double rainCooling = 0.0;       //what the rain has taken off the temperature, deg C

    double envAgl = 0.0;            //height above the ground, eased, m
    Vec3 windSteady;                //the mission's wind, its jumps eased, m/s
    Vec3 gustState;                 //the gust along the wind, across it and vertical, m/s

    double windSpeed = 0.0;         //m/s
    double windDirFrom = 0.0;       //deg, the direction it blows from
    Vec3 velWindWorldSpace;         //m/s
    Vec3 velGustWorldSpace;         //m/s
};

//The weather - one for every helicopter. environmentWeather solves it.
struct Weather {
    double envWeatherT = 0.0;       //mission time it was last solved, s
    double envBaseAlt = 0.0;        //ft
    double envBaseFat = 0.0;        //deg C
    double envSwing = 0.0;          //deg C
    double envDewPoint = 0.0;       //deg C
    double envAvgWind = 0.0;        //m/s
    bool envCycle = false;
    bool envIsDay = true;
    double envShare = 0.0;
    double envLayerSec = 0.0;       //s
    double envCloudDay = 1.0;
    double envCloudNight = 1.0;
    double envRain = 0.0;           //how far the rain has taken the air to saturation, 0..1
    double envRainRate = 0.0;       //mm/h
    double envRainT = -1.0;         //mission time the rain was last stepped, s - never, until the first solve
};

extern Weather weather;

void environmentVariables(Heli& heli);
void environment(Heli& heli);
void environmentGiven(Heli& heli);
void environmentWind(Heli& heli, const Vec3& windFelt, const Vec3& gust);
void environmentWeather();
Vec3 environmentGusts(Heli& heli, const Vec3& wind, double agl, double deltaTime);
double environmentWetBulb(double temperature, double vapour, double pressure);

double environmentSaturation(double temperature);
double environmentPressure(double altitude);
double environmentDewPoint(double vapour);

}

#endif
