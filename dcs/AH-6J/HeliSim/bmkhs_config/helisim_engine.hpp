/////////////////////////////////////////////////////////////////////////////////////////////
// Engine ////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    // Engines - the gas turbine model  /////////////////////////////////////////////////////////
    /////////////////////////////////////////////////////////////////////////////////////////////
    //numEngines is declared at the top of bmkhs_oh6a_config.hpp, beside useSystems - it is
    //the airframe's count, not an engine's property. No hitpoints here, so it IS the count.
    //One Allison T63-A-5A (250-C10): 317 shp takeoff, 270 shp normal, at 6000 rpm output.
    //The OH-6A torquemeter reads psi; 1 psi is taken as 1% of 317 shp, so 80 psi (the 252.5 shp
    //transmission limit) is 80%.
    class Engines {
        class Engine01 {
            name            = "eng01";
            damageRole      = "engines";
            damageRoleIndex = 0;

            //Whole-assembly properties - not owned by any one section.
            engineType  = "turboShaftEngine";   //dispatches to bmkhs_fnc_turboShaftEngine
            designRpm   = 6000;                 //100% Np, the shaft reference
            npFly       = 1.00;                 //governed Np in FLY, as a fraction of designRpm
            maxFuelFlow = 0.0122;               //kg/s per unit of fuel - the 250-C20B's, scaled by power
            powerKw     = 236.4;                //100% torque, 317 shp - the torque reference, refTq

            //Hard shutdowns - both CUT FUEL rather than restricting it.
            maxNg        = 1.10;                //mechanical fly weights
            npOvrspdProt = 0;                   //no electrical overspeed trip

            //Engine Limits - TM 55-1520-214-10 instrument markings
            oilPsiLimits[] = {0.385, 1.000};    //50 psi minimum for flight / 130 psi maximum
            ngMin          = 0.59;              //N1 minimum, engine unloaded
            ngLimits[]     = {{1.04, 15, 10}, {1.05, 0, 20}};          //104% normal, 105% 15 s
            npLimits[]     = {{1.04, 15, 10}, {1.10, 0, 20}};          //104% max, 110% 15 s
            tqLimits[]     = {{0.70, 300, 5}, {0.80, 0, 10}};         //70 psi continuous, 80 psi 5 min
            tgtLimits[]    = {{693, 300, 1000}, {749, 6, 2000}, {843, 0, 2000}};   //TOT
            tqLimitsSe[]   = {{0.70, 300, 5}, {0.80, 0, 10}};
            tgtLimitsSe[]  = {{693, 300, 1000}, {749, 6, 2000}, {843, 0, 2000}};

            //Compressor - stations 2 -> 3.
            class Compressor {
                pressureRatio = 6.2;     //at Ng 1.0
                massFlow      = 1.36;    //kg/s at Ng 1.0, standard day - 3.0 lb/s
                inletDiameter = 0.396;   //m - for inlet losses, not yet modelled
                ramRecovery   = 1.0;     //share of the ram pressure rise the inlet keeps

                //Spooling down only - an unfired compressor is pure load, and that stops it.
                compDrag      = 3.4;     //as compDrag * ng^2
                compDragFloor = 0.10;    //finishes the stop - ng^2 alone only asymptotes

                //Airflow trim by FAT, {FAT, multiplier} - the OGE chart's engine-limited cells. 15 C held.
                //TODO(OH6A): untrimmed - fit from the OH-6A's max torque available chart.
                airflowTable[] = {
                     {-40, 1.0000}
                    ,{ 15, 1.0000}
                    ,{ 40, 1.0000}
                };

                //Compressor map - compressor_map.py tools/oh6a_ratings.txt --smooth (Core 1.6.1.0): MCP 15 C
                //85.1% N1 0.9697 693 C, TOP 15 C 100.0% N1 0.9998 749 C. Held-collective swing 0.000 to
                //collective 0.90; 0.21-0.26 at 0.95 and 1.00, the 843 C TGT limiter past the 80% torque limit.
                compressorMap[] = {
                     {0.0000, 0.1612, 0.0000, 0.544, 0.0000}
                    ,{0.0500, 0.1625, 0.0116, 0.544, 0.0037}
                    ,{0.1000, 0.1665, 0.0329, 0.544, 0.0158}
                    ,{0.1500, 0.1730, 0.0604, 0.544, 0.0348}
                    ,{0.2000, 0.1824, 0.0930, 0.544, 0.0610}
                    ,{0.2500, 0.1949, 0.1300, 0.544, 0.0938}
                    ,{0.3000, 0.2107, 0.1709, 0.544, 0.1326}
                    ,{0.3500, 0.2305, 0.2153, 0.544, 0.1770}
                    ,{0.4000, 0.2545, 0.2631, 0.544, 0.2261}
                    ,{0.4500, 0.2832, 0.3139, 0.544, 0.2792}
                    ,{0.5000, 0.3174, 0.3676, 0.544, 0.3357}
                    ,{0.5500, 0.3577, 0.4241, 0.544, 0.3949}
                    ,{0.6000, 0.4049, 0.4833, 0.544, 0.4564}
                    ,{0.6173, 0.4230, 0.5043, 0.544, 0.4781}
                    ,{0.6768, 0.4925, 0.5891, 0.595, 0.4779}
                    ,{0.7546, 0.6030, 0.7130, 0.642, 0.4882}
                    ,{0.7596, 0.6114, 0.7213, 0.644, 0.4894}
                    ,{0.7646, 0.6201, 0.7296, 0.646, 0.4909}
                    ,{0.7696, 0.6290, 0.7379, 0.647, 0.4926}
                    ,{0.7746, 0.6382, 0.7461, 0.649, 0.4945}
                    ,{0.7796, 0.6477, 0.7545, 0.651, 0.4966}
                    ,{0.7846, 0.6574, 0.7630, 0.652, 0.4990}
                    ,{0.7896, 0.6674, 0.7717, 0.654, 0.5015}
                    ,{0.7946, 0.6777, 0.7806, 0.655, 0.5042}
                    ,{0.7996, 0.6884, 0.7898, 0.656, 0.5070}
                    ,{0.8046, 0.6994, 0.7993, 0.657, 0.5099}
                    ,{0.8096, 0.7107, 0.8092, 0.657, 0.5130}
                    ,{0.8125, 0.7174, 0.8152, 0.657, 0.5148}
                    ,{0.8196, 0.7348, 0.8314, 0.657, 0.5201}
                    ,{0.8246, 0.7479, 0.8444, 0.656, 0.5248}
                    ,{0.8296, 0.7616, 0.8583, 0.656, 0.5300}
                    ,{0.8346, 0.7759, 0.8728, 0.655, 0.5357}
                    ,{0.8396, 0.7905, 0.8878, 0.655, 0.5417}
                    ,{0.8446, 0.8055, 0.9029, 0.654, 0.5479}
                    ,{0.8496, 0.8208, 0.9178, 0.653, 0.5542}
                    ,{0.8546, 0.8362, 0.9324, 0.652, 0.5604}
                    ,{0.8596, 0.8517, 0.9463, 0.652, 0.5664}
                    ,{0.8646, 0.8671, 0.9592, 0.651, 0.5720}
                    ,{0.8696, 0.8824, 0.9709, 0.651, 0.5773}
                    ,{0.8746, 0.8976, 0.9812, 0.650, 0.5819}
                    ,{0.8818, 0.9188, 0.9928, 0.650, 0.5872}
                    ,{0.8846, 0.9269, 0.9962, 0.650, 0.5888}
                    ,{0.8896, 0.9413, 1.0004, 0.650, 0.5908}
                    ,{0.8946, 0.9558, 1.0020, 0.651, 0.5918}
                    ,{0.8996, 0.9702, 1.0008, 0.651, 0.5914}
                    ,{0.9046, 0.9846, 0.9965, 0.652, 0.5897}
                    ,{0.9091, 0.9976, 0.9898, 0.652, 0.5869}
                    ,{0.9167, 1.0196, 0.9760, 0.653, 0.5810}
                    ,{0.9196, 1.0278, 0.9708, 0.653, 0.5788}
                    ,{0.9246, 1.0417, 0.9617, 0.654, 0.5750}
                    ,{0.9296, 1.0555, 0.9527, 0.654, 0.5711}
                    ,{0.9346, 1.0691, 0.9436, 0.655, 0.5672}
                    ,{0.9396, 1.0826, 0.9346, 0.655, 0.5634}
                    ,{0.9446, 1.0960, 0.9255, 0.656, 0.5595}
                    ,{0.9500, 1.1104, 0.9157, 0.656, 0.5554}
                    ,{0.9546, 1.1226, 0.9074, 0.656, 0.5518}
                    ,{0.9596, 1.1357, 0.8983, 0.657, 0.5480}
                    ,{0.9646, 1.1487, 0.8893, 0.657, 0.5441}
                    ,{0.9696, 1.1616, 0.8802, 0.657, 0.5403}
                    ,{0.9746, 1.1744, 0.8712, 0.658, 0.5364}
                    ,{0.9796, 1.1873, 0.8621, 0.658, 0.5326}
                    ,{0.9846, 1.2001, 0.8531, 0.658, 0.5287}
                    ,{0.9896, 1.2129, 0.8440, 0.658, 0.5249}
                    ,{0.9946, 1.2257, 0.8350, 0.659, 0.5210}
                    ,{1.0000, 1.2396, 0.8252, 0.659, 0.5168}
                };

                //Start thresholds - discrete events the model branches on.
                lightOffNg = 0.15;       //fuel introduced
                selfSustNg = 0.58;       //starter cuts out - N1 58% (5-9.1)
                //Where the start fuel ramp reaches full and residual heat has faded. Raise it
                //to hold fuel lean longer and peak cooler.
                idleNg     = 0.62;       //62% N1 minimum driving the rotor

                //Ng limiter - ngLimitMax min (ngLimitBase + ngLimitSlope * FAT).
                ngLimitMax   = 1.05;
                ngLimitBase  = 1.05;
                ngLimitSlope = 0.0;
            };

            //Combustor - stations 3 -> 4.
            class Combustor {
                fuelLhv             = 43000;    //kJ/kg - JP-8
                combustorEfficiency = 0.99;

                maxTgt      = 843;       //deg C - TGT limiter, twin engine
                maxTgtSe    = 843;       //deg C - TGT limiter, single engine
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
                fuelIdle = 0.531;        //settles Ng at 0.62 - compressor_map.py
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
