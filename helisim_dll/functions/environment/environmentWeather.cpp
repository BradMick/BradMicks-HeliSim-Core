/* ----------------------------------------------------------------------------
Function: environmentWeather

Description:
    The environment setting's own numbers, and what the mission's clock and
    sky make of the day: the weather, one for every helicopter. environment
    calls this once every ENV_WEATHER_PERIOD.

Parameters:
    None

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/util/util.h"

#include <algorithm>

#include "functions/core/core.hpp"

namespace bmkhs {

Weather weather{.envWeatherT = -ENV_WEATHER_PERIOD};

void environmentWeather() {
    const Mission& mission = coreMission();
    const Settings& settings = coreSettings();

    //The setting: base altitude ft, base FAT deg C - its mean - with its daily swing and dew point, deg C,
    //and the average wind, m/s, and cloud, 0..1, that swing was measured in. A region is the mean of its
    //countries' averages, summer June to August and winter December to February.
    double baseAlt  = 0.0;
    double baseFAT  = 0.0;
    double swing    = 0.0;
    double dewPoint = 0.0;
    double avgWind  = 0.0;
    double avgCloud = 0.0;
    switch (settings.helisimEnvironment) {
        //Fixed and dry: no swing, and nothing reads its dew point, wind or cloud
        case ISA_STD:
            baseAlt  = 0;
            baseFAT  = 15.0;
            break;
        case EUROPE_SUMMER:
            baseAlt  = 800;
            baseFAT  = 18.0;
            swing    = 5.0;
            dewPoint = 12.0;
            avgWind  = 2.7;
            avgCloud = 0.55;
            break;
        case EUROPE_WINTER:
            baseAlt  = 800;
            baseFAT  = -3.0;
            swing    = 3.0;
            dewPoint = -4.0;
            avgWind  = 3.6;
            avgCloud = 0.79;
            break;
        case MIDDLE_EAST_SUMMER:
            baseAlt  = 1800;
            baseFAT  = 31.0;
            swing    = 7.0;
            dewPoint = 14.0;
            avgWind  = 3.2;
            avgCloud = 0.25;
            break;
        case MIDDLE_EAST_WINTER:
            baseAlt  = 1800;
            baseFAT  = 14.0;
            swing    = 5.0;
            dewPoint = 6.0;
            avgWind  = 2.7;
            avgCloud = 0.41;
            break;
        case CENTRAL_ASIA_SUMMER:
            baseAlt  = 5000;
            baseFAT  = 22.0;
            swing    = 7.0;
            dewPoint = 8.0;
            avgWind  = 2.5;
            avgCloud = 0.31;
            break;
        case CENTRAL_ASIA_WINTER:
            baseAlt  = 5000;
            baseFAT  = -4.0;
            swing    = 5.0;
            dewPoint = -10.0;
            avgWind  = 2.4;
            avgCloud = 0.61;
            break;
        case ASIA_SUMMER:
            baseAlt  = 3100;
            baseFAT  = 21.0;
            swing    = 5.0;
            dewPoint = 16.0;
            avgWind  = 1.9;
            avgCloud = 0.63;
            break;
        case ASIA_WINTER:
            baseAlt  = 3100;
            baseFAT  = -2.0;
            swing    = 5.0;
            dewPoint = -7.0;
            avgWind  = 2.5;
            avgCloud = 0.43;
            break;
    }

    //The day. No sunrise or no sunset, as inside a polar circle, is no daily cycle.
    const double dayTime = mission.dayTime;
    const double sunrise = mission.sunrise;
    const double sunset  = mission.sunset;
    const bool cycle = sunrise >= 0.0 && sunset > sunrise;
    bool isDay = true;
    //By night, the share of the dawn's drop the surface has reached; by day, the share of it still to burn off
    double share = 0.0;
    //Seconds the night's cold layer has been cooling, by night, or had been by dawn, by day
    double layerSec = 0.0;
    if (cycle) {
        const double dayLength   = sunset - sunrise;
        const double nightLength = 24.0 - dayLength;
        isDay = dayTime >= sunrise && dayTime < sunset;
        if (isDay) {
            //The sun's heating so far, as a share of the day's (Stull 18.2), burns the night's cold layer off
            //from the ground up: 1 - u + u ln u of its heat is gone when u of the dawn drop is left at the surface.
            const double heat = (1.0 - cosDeg(180.0 * (dayTime - sunrise) / dayLength)) / 2.0;
            double lo = 0.0;
            double hi = 1.0;
            for (int i = 1; i <= 20; ++i) {
                const double mid = (lo + hi) / 2.0;
                if (((1.0 - mid) + (mid * std::log(mid))) > heat) lo = mid;
                else hi = mid;
            }
            share    = (lo + hi) / 2.0;
            layerSec = nightLength * 3600.0;
        } else {
            //The surface cools as the square root of the time since sunset (Stull 18.1, 18.4, 18.5)
            double since = dayTime - sunset;
            if (since < 0.0) since = since + 24.0;
            share    = std::sqrt(since / nightLength);
            layerSec = since * 3600.0;
        }
    }

    //Cloud against the region's average: the day's warming by the sunlight it lets through, the night's
    //cooling by the heat it lets out
    const double overcast   = mission.overcast;
    const double cloudDay   = (1.0 - (ENV_CLOUD_DAY * overcast))   / (1.0 - (ENV_CLOUD_DAY * avgCloud));
    const double cloudNight = (1.0 - (ENV_CLOUD_NIGHT * overcast)) / (1.0 - (ENV_CLOUD_NIGHT * avgCloud));

    //Rain. The mission's rain, 0..1, is a rain rate through three even bands - light, moderate and heavy. The
    //rain water that rate holds in the air, and what it evaporates into the air, are the Kessler scheme's
    //(Klemp and Wilhelmson 1978, as the WRF model's module_mp_kessler has them). Evaporating, it takes the air
    //cooler and wetter toward its wet-bulb temperature, while the air mixes back out at ENV_RAIN_RECOVERY:
    //envRain is how far it is there, 0..1. Solved in the setting's own air - its mean FAT and dew point at
    //its base altitude. Standard Day has none.
    double rainRate = 0.0;
    if (settings.helisimEnvironment == ISA_STD) {
        weather.envRain  = 0.0;
        weather.envRainT = -1.0;
    } else {
        constexpr std::array<std::array<double, 2>, 4> bands{{
             {0.0,       0.0}
            ,{1.0 / 3.0, ENV_RAIN_LIGHT}
            ,{2.0 / 3.0, ENV_RAIN_MODERATE}
            ,{1.0,       ENV_RAIN_TOP}
        }};
        rainRate = mathLinearInterp(bands, mission.rain)[1];

        //The setting's air, and its wet-bulb: pressure hPa, mixing ratios kg/kg
        const double pressure      = environmentPressure(baseAlt * FEET_TO_METERS);
        const double vapour        = std::min(environmentSaturation(dewPoint), environmentSaturation(baseFAT));
        const double mixing        = (VAPOUR_MASS_RATIO * vapour) / (pressure - vapour);
        const double wetBulb       = environmentWetBulb(baseFAT, vapour, pressure);
        const double wetBulbVapour = environmentSaturation(wetBulb);
        const double toSaturate    = std::max(((VAPOUR_MASS_RATIO * wetBulbVapour) / (pressure - wetBulbVapour)) - mixing, 1.0e-9);

        //The rate, 1/s, at which the rain closes what is left to saturation, with the air that far of the way there
        const auto closing = [&](double reached) {
            const double far        = std::min(reached, 0.999);
            const double temp       = baseFAT - (far * (baseFAT - wetBulb));
            const double mix        = mixing + (far * toSaturate);
            const double saturated  = environmentSaturation(temp);
            const double mixSat     = (VAPOUR_MASS_RATIO * saturated) / (pressure - saturated);
            const double rho        = (pressure * 100.0) / (GAS_CONSTANT_DRY_AIR * (temp + DEG_C_TO_KELVIN));
            //Rain water, g/cm3, for the rate: the rate is the water times its fall speed,
            //36.34 (water)^0.1364 sqrt(sea level density / density) m/s, turned round
            const double water      = 0.001 * std::pow(rainRate / (3600.0 * 36.34 * std::pow(0.001, 0.1364) * std::sqrt(ISA_STD_DAY_AIR_DENSITY / rho)), 1.0 / 1.1364);
            //What it evaporates, kg/kg s - pressure in Pa and density in g/cm3, as the scheme has them
            const double evaporated = (((1.6 + (124.9 * std::pow(water, 0.2046))) * std::pow(water, 0.525)) / ((2.55e8 / ((pressure * 100.0) * mixSat)) + 5.4e5)) * (std::max(mixSat - mix, 0.0) / ((0.001 * rho) * mixSat));
            return evaporated / (toSaturate * (1.0 - far));
        };

        if (weather.envRainT < 0.0) {
            //The first solve: a mission that opens in rain has been in it a while, so the air starts settled,
            //where the rain's closing and the mixing balance
            double lo = 0.0;
            double hi = 1.0;
            for (int i = 1; i <= 20; ++i) {
                const double mid = (lo + hi) / 2.0;
                if ((closing(mid) * (1.0 - mid)) > (mid / ENV_RAIN_RECOVERY)) lo = mid;
                else hi = mid;
            }
            weather.envRain = (lo + hi) / 2.0;
        } else {
            //Toward where the two balance, at the rate of the two together
            const double rate = closing(weather.envRain) + (1.0 / ENV_RAIN_RECOVERY);
            weather.envRain = utilSmooth(weather.envRain, 1.0 - (1.0 / (ENV_RAIN_RECOVERY * rate)), mission.missionTime - weather.envRainT, 1.0 / rate);
        }
        weather.envRainT = mission.missionTime;
    }

    weather.envRainRate   = rainRate;
    weather.envBaseAlt    = baseAlt;
    weather.envBaseFat    = baseFAT;
    weather.envSwing      = swing;
    weather.envDewPoint   = dewPoint;
    weather.envAvgWind    = avgWind;
    weather.envCycle      = cycle;
    weather.envIsDay      = isDay;
    weather.envShare      = share;
    weather.envLayerSec   = layerSec;
    weather.envCloudDay   = cloudDay;
    weather.envCloudNight = cloudNight;
}

}
