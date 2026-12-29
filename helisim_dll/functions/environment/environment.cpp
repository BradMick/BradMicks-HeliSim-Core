/* ----------------------------------------------------------------------------
Function: environment

Description:
    The air the aircraft is in: pressure altitude, free air temperature,
    pressure, dew point and density where it is now, and the wind and gust on
    it.

    The environment setting is the base - a region's elevation, mean
    temperature, daily swing and dew point. The mission moves it: the clock
    through the day, overcast and wind the size of the swing, fog the moisture,
    rain both - cooler and wetter, toward the air's wet-bulb temperature.
    Standard Day is the standard atmosphere, dry, whatever the mission does.

    Pressure is the standard atmosphere's at the pressure altitude. The free
    air is the setting's mean, lapsed at the standard rate. The day's swing
    sits on the ground: the afternoon's air falls at the dry adiabatic rate
    above the ground until it meets the free air, and stays aloft overnight;
    the night cools the surface under it in a layer that thins exponentially
    with height (Stull, Practical Meteorology, eq. 18.3), and the morning burns
    that layer off from the ground up.

    Where the sim has its own air, that is taken instead - environmentGiven.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

void environment(Heli& heli) {
    if (heli.sim.airGiven) {
        environmentGiven(heli);
        return;
    }

    const Mission& mission = coreMission();
    const Settings& settings = coreSettings();
    Environment& env = heli.environment;

    //The weather - the setting's numbers, the day and the sky - is one for every helicopter, solved once
    //every ENV_WEATHER_PERIOD by whichever of them gets here first
    if (mission.missionTime >= weather.envWeatherT + ENV_WEATHER_PERIOD) {
        weather.envWeatherT = mission.missionTime;
        environmentWeather();
    }
    const double baseAlt     = weather.envBaseAlt;
    const double baseFAT     = weather.envBaseFat;
    const double swing       = weather.envSwing;
    const double dewPoint    = weather.envDewPoint;
    const double avgWind     = weather.envAvgWind;
    const bool   cycle       = weather.envCycle;
    const bool   isDay       = weather.envIsDay;
    const double share       = weather.envShare;
    const double layerSec    = weather.envLayerSec;
    const double cloudDay    = weather.envCloudDay;
    const double cloudNight  = weather.envCloudNight;
    const double rain        = weather.envRain;
    const bool   standardDay = settings.helisimEnvironment == ISA_STD;
    //environmentVariables solves this once at init, before the first frame: nothing is eased then
    const double deltaTime   = heli.state.deltaTime;

    //Height above the map's sea level, and above the ground - the sea where there is no ground. The height
    //above ground is eased, so a cliff edge is a drift in temperature and not a step.
    const double asl       = heli.sim.posASL.z;
    const double aglNow    = std::max(asl - std::max(heli.sim.terrainHeightASL, 0.0), 0.0);
    const double agl       = utilSmooth(env.envAgl, aglNow, deltaTime, ENV_AGL_TIME);
    env.envAgl = agl;
    const double groundAsl = asl - agl;

    //The steady wind: the mission's, its jumps eased
    const Vec3 windNow{mission.wind.x, mission.wind.y, 0.0};
    const Vec3 windSteady = utilSmooth(env.windSteady, windNow, deltaTime, ENV_WIND_TIME);
    env.windSteady = windSteady;
    const double windSteadySpeed = vectorMagnitude(windSteady);

    //Exact - the physics computes from these; a display rounds them for itself
    //Pressure altitude, ft, and the standard atmosphere's pressure there
    const double altitude = baseAlt + (asl * METERS_TO_FEET);
    const double pressure = environmentPressure(altitude * FEET_TO_METERS);

    //Free air: the setting's mean, lapsed
    double temperature = baseFAT - (ISA_LAPSE * asl);

    //The setting's vapour at its base thins with pressure
    const double pressureBase = environmentPressure(baseAlt * FEET_TO_METERS);
    const double vapourBase   = environmentSaturation(dewPoint);

    if (!standardDay && cycle) {
        //The afternoon's surface above the mean and the dawn's below it are the measured swing at the region's
        //average cloud, each narrowed or widened by the cloud there is. The night's whole drop from the
        //afternoon is deeper in less wind than the region's average and shallower in more (Stull 18.4, 18.5).
        const double windNight   = std::max(windSteadySpeed, ENV_NIGHT_WIND_MIN);
        const double rise        = swing * cloudDay;
        const double drop        = (rise + (swing * cloudNight)) * std::pow(avgWind / windNight, 0.75);
        //A calm night cools the surface no further than its dew point - or the average dawn, where that is the colder
        const double groundFree  = baseFAT - (ISA_LAPSE * groundAsl);
        const double dewGround   = environmentDewPoint(vapourBase * environmentPressure((baseAlt * FEET_TO_METERS) + groundAsl) / pressureBase);
        const double dropLimit   = std::max((groundFree + rise) - std::min(dewGround, groundFree - swing), 0.0);
        //The night layer's e-folding height
        const double layerHeight = std::max(ENV_NIGHT_LAYER_A * std::pow(windNight, 0.75) * std::sqrt(layerSec), 0.1);
        double deficit = 0.0;
        if (isDay) {
            //Mixed from the ground up to where the dawn's layer is weaker than what is left of it at the surface
            const double dawn = std::min(drop, dropLimit);
            deficit = std::min(share * dawn, dawn * std::exp(-agl / layerHeight));
        } else {
            deficit = std::min(drop * share, dropLimit) * std::exp(-agl / layerHeight);
        }
        //The afternoon's air falls at the dry adiabatic rate above the ground until it meets the free air
        temperature = temperature + std::max(rise - ((DRY_ADIABATIC_LAPSE - ISA_LAPSE) * agl), 0.0) - deficit;
    }

    //Vapour: none on a standard day; saturated in fog; never more than the air can hold
    double vapour = 0.0;
    //What the rain has taken off the temperature, deg C
    double rainCooling = 0.0;
    if (!standardDay) {
        vapour = std::min(vapourBase * pressure / pressureBase, environmentSaturation(temperature));
        //Rain: the air here is that far of the way to its wet-bulb temperature - cooler, and wetter by the vapour
        //whose evaporation cooled it. Before the fog, so the air is as cool under the fog's top as over it.
        if (rain > 0.0) {
            const double wetBulb       = environmentWetBulb(temperature, vapour, pressure);
            const double wetBulbVapour = environmentSaturation(wetBulb);
            double mixing              = (VAPOUR_MASS_RATIO * vapour) / (pressure - vapour);
            mixing      = mixing + (rain * (((VAPOUR_MASS_RATIO * wetBulbVapour) / (pressure - wetBulbVapour)) - mixing));
            rainCooling = rain * (temperature - wetBulb);
            temperature = temperature - rainCooling;
            vapour      = std::min((mixing * pressure) / (VAPOUR_MASS_RATIO + mixing), environmentSaturation(temperature));
        }
        //Fog: saturated below its top
        if (agl < mission.fog * ENV_FOG_TOP) vapour = environmentSaturation(temperature);
    }
    const double airDensity = ((pressure - (VAPOUR_DENSITY_DEFICIT * vapour)) * 100.0) / (GAS_CONSTANT_DRY_AIR * (temperature + DEG_C_TO_KELVIN));

    env.barAlt      = altitude;
    env.fat         = temperature;
    env.pressure    = pressure;
    env.dewPoint    = environmentDewPoint(vapour);
    env.rho         = airDensity;
    env.rainCooling = rainCooling;

    //What the cockpit reads and the airframe feels: the steady wind - still air with wind disabled, so a
    //test is not confounded by the mission weather
    const Vec3 windFelt = settings.windDisabled ? Vec3{} : windSteady;
    if (settings.rotorModel == 0) {
        environmentWind(heli, windFelt, environmentGusts(heli, windFelt, agl, deltaTime));
    } else {
        //The blade element rotor flies in still air; the cockpit still reads the wind
        environmentWind(heli, windFelt, Vec3{});
        env.velWindWorldSpace = Vec3{};
    }
}

}
