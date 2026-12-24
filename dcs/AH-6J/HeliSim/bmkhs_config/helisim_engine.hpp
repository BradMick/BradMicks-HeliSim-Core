/////////////////////////////////////////////////////////////////////////////////////////////
// Engine ////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Engines - the gas turbine model  /////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //numEngines is declared at the top of bmkhs_ah6j_config.hpp, beside useSystems - it is
    //the airframe's count, not an engine's property. No hitpoints here, so it IS the count.
    //The AH-6J's Allison 250-C30: 650 shp takeoff and maximum continuous (Forecast International F642, 2011,
    //from FAA TCDS E4CE). The torquemeter reads psi; 1 psi is taken as 1% of 718.75 shp (80 psi = 575 shp,
    //the AH-6J's TM 5-12), so 80 psi is 80%.
    class Engines {
        class Engine01 {
            name            = "eng01";
            damageRole      = "engines";
            damageRoleIndex = 0;

            //Whole-assembly properties - not owned by any one section.
            engineType  = "turboShaftEngine";   //dispatches to bmkhs_fnc_turboShaftEngine
            designRpm   = 6016;                 //100% Np, the shaft reference - the user's, 2026-12-24
            npFly       = 1.00;                 //governed Np in FLY, as a fraction of designRpm
            maxFuelFlow = 0.0277;               //kg/s per unit of fuel - the 250-C20B's, scaled by power (0.0122 at 236.4 kW)
            powerKw     = 535.97;               //100 psi, 718.75 shp: 80 psi = 575 shp, TM 5-12 (p5-6, Change 1)

            //Hard shutdowns - both CUT FUEL rather than restricting it.
            maxNg        = 1.10;                //mechanical fly weights
            npOvrspdProt = 0;                   //no electrical overspeed trip

            //Engine Limits - AH-6J Fig 5-1, Quick Reference Sheet - Limitations
            oilPsiLimits[] = {0.385, 1.000};    //50 psi minimum / 130 psi maximum; the minimums by N1 (90 psi from 79%, 115 above 94%) are not modelled
            ngMin          = 0.59;              //N1 59% minimum, autorotation idle
            ngLimits[] =
            {
             {1.05, 10, 10}
            ,{1.06,  0, 20}
            };          //105% continuous, 106% 10 s
            npLimits[] =
            {
             {1.065, 0, 20}
            };                         //106.5% maximum
            tqLimits[] =
            {
             {0.59, 30,   5}
            ,{0.63, 10, 7.5}
            ,{0.80,  0,  10}
            };   //59 psi continuous, 63 30 s, 80 10 s; 70-80 for heavy takeoff and landing only
            tgtLimits[] =
            {
             {694, 300, 1000}
            ,{768,  12, 2000}
            ,{905,   0, 2000}
            };   //TOT: 694 continuous, 768 5 min, 905 12 s
            tqLimitsSe[] =
            {
             {0.59, 30,   5}
            ,{0.63, 10, 7.5}
            ,{0.80,  0,  10}
            };
            tgtLimitsSe[] =
            {
             {694, 300, 1000}
            ,{768,  12, 2000}
            ,{905,   0, 2000}
            };

            //Compressor - stations 2 -> 3.
            class Compressor {
                pressureRatio = 8.5;     //at Ng 1.0 - 250-C30, F642 p3
                massFlow      = 2.54;    //kg/s at Ng 1.0, standard day - 5.6 lb/s, 250-C30, F642 p3
                inletDiameter = 0.396;   //m - for inlet losses, not yet modelled
                ramRecovery   = 1.0;     //share of the ram pressure rise the inlet keeps

                //Spooling down only - an unfired compressor is pure load, and that stops it.
                compDrag      = 3.4;     //as compDrag * ng^2
                compDragFloor = 0.10;    //finishes the stop - ng^2 alone only asymptotes

                //Airflow trim by FAT, {FAT, multiplier} - the OGE chart's engine-limited cells. 15 C held.
                //Untrimmed: the AH-6J's one chart point is at 15 C (8,000 ft, 1,497 kg), the row held at 1.0.
                //airflow_trim.py, 2026-12-17: 67.4% there at 768 C; the TM hovers at 62 psi. The rig's hover did not trim.
                airflowTable[] =
                {
                 {-40, 1.0000}
                ,{ 15, 1.0000}
                ,{ 40, 1.0000}
                };

                //Compressor map - compressor_map.py tools/ah6j_ratings.txt (2026-12-17): TOP 15 C 90.4% torque, N1 0.9999,
                //768 C. Held-collective swing on the fitted rotor: 15 fps 0.37-0.96 from collective 0.35 to 0.85, 20 fps
                //0.51-0.91 from 0.70 to 0.85; 0.000 elsewhere. The guide asks 0.000 everywhere. Flown 2026-12-18: a small torque swing below 22 fps.
                compressorMap[] =
                {
                 {0.0000, 0.1176, 0.0000, 0.544, 0.0000}
                ,{0.0500, 0.1187, 0.0116, 0.544, 0.0037}
                ,{0.1000, 0.1221, 0.0329, 0.544, 0.0158}
                ,{0.1500, 0.1277, 0.0604, 0.544, 0.0348}
                ,{0.2000, 0.1359, 0.0930, 0.544, 0.0610}
                ,{0.2500, 0.1469, 0.1300, 0.544, 0.0938}
                ,{0.3000, 0.1610, 0.1709, 0.544, 0.1326}
                ,{0.3500, 0.1788, 0.2153, 0.544, 0.1770}
                ,{0.4000, 0.2008, 0.2631, 0.544, 0.2261}
                ,{0.4500, 0.2277, 0.3139, 0.544, 0.2792}
                ,{0.5000, 0.2603, 0.3676, 0.544, 0.3357}
                ,{0.5500, 0.2994, 0.4241, 0.544, 0.3949}
                ,{0.6000, 0.3463, 0.4833, 0.544, 0.4564}
                ,{0.6173, 0.3645, 0.5043, 0.544, 0.4781}
                ,{0.6768, 0.4357, 0.5891, 0.595, 0.4779}
                ,{0.7546, 0.5525, 0.7130, 0.642, 0.4882}
                ,{0.8125, 0.6774, 0.8152, 0.657, 0.5148}
                ,{0.8175, 0.6908, 0.8248, 0.657, 0.5186}
                ,{0.8225, 0.7053, 0.8348, 0.656, 0.5232}
                ,{0.8275, 0.7206, 0.8448, 0.655, 0.5282}
                ,{0.8325, 0.7363, 0.8539, 0.654, 0.5332}
                ,{0.8369, 0.7502, 0.8609, 0.654, 0.5372}
                ,{0.8425, 0.7681, 0.8687, 0.654, 0.5420}
                ,{0.8475, 0.7844, 0.8755, 0.654, 0.5462}
                ,{0.8525, 0.8010, 0.8820, 0.653, 0.5504}
                ,{0.8575, 0.8179, 0.8882, 0.653, 0.5545}
                ,{0.8625, 0.8350, 0.8942, 0.653, 0.5586}
                ,{0.8675, 0.8522, 0.9000, 0.653, 0.5626}
                ,{0.8725, 0.8696, 0.9055, 0.653, 0.5666}
                ,{0.8775, 0.8871, 0.9107, 0.653, 0.5705}
                ,{0.8825, 0.9047, 0.9158, 0.653, 0.5744}
                ,{0.8875, 0.9222, 0.9205, 0.653, 0.5783}
                ,{0.8925, 0.9398, 0.9250, 0.653, 0.5821}
                ,{0.8975, 0.9573, 0.9293, 0.653, 0.5858}
                ,{0.9025, 0.9747, 0.9333, 0.653, 0.5895}
                ,{0.9091, 0.9974, 0.9383, 0.652, 0.5943}
                };

                //Start thresholds - discrete events the model branches on.
                lightOffNg = 0.15;       //fuel introduced
                selfSustNg = 0.58;       //starter cuts out - N1 58% (5-9.1)
                //Where the start fuel ramp reaches full and residual heat has faded. Raise it
                //to hold fuel lean longer and peak cooler.
                idleNg     = 0.64;       //64% N1 minimum driving the rotor, AH-6J Fig 5-1

                //Ng limiter - ngLimitMax min (ngLimitBase + ngLimitSlope * FAT).
                ngLimitMax   = 1.05;
                ngLimitBase  = 1.05;
                ngLimitSlope = 0.0;
            };

            //Combustor - stations 3 -> 4.
            class Combustor {
                fuelLhv             = 43000;    //kJ/kg - JP-8
                combustorEfficiency = 0.99;

                maxTgt      = 905;       //deg C - TGT limiter, twin engine
                maxTgtSe    = 905;       //deg C - TGT limiter, single engine
                startTgt    = 927;       //deg C - the transient START limit, not the peak
                startMinTgt = 80;        //deg C - below this before the power lever is moved

                //How violently an un-purged engine runs away, latched from TGT at the lever.
                residualHeatGain = 0.003;
            };

            //Compressor turbine - stations 4 -> 4.5. Drives the compressor, steps Ng; TGT is read here.
            class CompressorTurbine {
                turbineEfficiency = 0.88;
                spoolInertia      = 5.0; //how fast Ng answers a torque change
            };

            //The free turbine - stations 4.5 -> 5. Np is state with its own torque balance.
            class PowerTurbine {
                ptEfficiency  = 0.88;    //isentropic efficiency
                ptInertia     = 0.60;    //the free turbine's own inertia
                ptDrag        = 0.06;    //drag on a released turbine, as ptDrag * np^2
                ptDragFloor   = 0.05;    //finishes the stop - windmilling only
            };

            //The ECU - what it schedules, and the ceilings it will not pass.
            class Governor {
                //Minimum fuel the power lever schedules.
                fuelIdle = 0.464;        //settles Ng at 0.64 - compressor_map.py (Ng 0.6405, 443 C)
                fuelFly  = 3.136;        //WIDE OPEN - the governor cuts back from here

                //Fuel metered at light-off as a fraction of idle fuel. Sets the start PEAK.
                startFuelBase = 0.06;     //keeps the start peak under 749 C in every Core environment, lever to IDLE at once (rig worst 717 C, Central Asia Summer; 634 C standard day) - not fitted to OH-6A start data

                ffwdGain = 1.00;         //collective anticipation - the load demand spindle

                leverTravelTime = 15.0;   //seconds, idle to fly - the fuel ramp, Np and the lever animation
                loadShareGain   = 8.0;   //how hard an engine below its matched partners trims up to them

                //Np governor, {kp, ki, kd, ki_clamp}.
                pid[] = {80.0000, 40.0000, 0.0000, 0.0750};

                gate[] = {};             //nothing gates it - no systems modelled here
            };

            //Air turbine or electric, and what it needs available before the spool turns.
            //No systems are modelled here, so nothing gates it.
            class Starter {
                type   = "pneumatic";
                torque    = 0.45;               //maximum, on the spool, normalised - then power-limited
                motoringNg = 0.25;              //starter alone, no fuel
                gate[] = {};
            };
        };
    };
