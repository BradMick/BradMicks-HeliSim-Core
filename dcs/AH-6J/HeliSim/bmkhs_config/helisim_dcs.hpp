/////////////////////////////////////////////////////////////////////////////////////////////
// DCS //////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//Read in DCS alone. The Arma pack has no such file.

    //m, the model's origin over the ground on its skids: the mod's own radar altimeter's (Avionics.lua).
    //The debug window's RALT is less it.
    dcsOriginHeight = 1.718;

    //GUNS - DCS weighs a gun's rounds as their bullets alone; Core adds the rest, by the rounds left.
    //  station      - DCS's number for the station, 0 up
    //  arm[]        - {lateral, longitudinal, vertical} in m, the fuel tanks' frame: where the rounds are
    //  roundMass    - kg, one linked round
    //  roundMassDcs - kg, what DCS weighs it as
    //7.62 mm: 0.0275 linked, the Arma pack's; DCS's the mean of the mod's belt, 1,1,2,2,2,3 (0.00952, 0.00975, 0.0092), which its
    //weight of 2026-12-25 fits. .50: 33 lb per 100 linked, the user's; DCS's from the bullets' real weights, 3 M2 to 1 M20.
    //The cans' FS 101.64, the user's for the M134. Their BL, the rear seats' 12.2, and height are estimates.
    //TODO(AH6J): the .50's cans and what DCS weighs its rounds as.
    numDcsGuns = 4;
    class DcsGuns {
        class Gun01 {  //left outboard, GAU-19
            station      = 0;
            arm[]        = {-0.310, -0.042, -0.650};
            roundMass    = 0.150;
            roundMassDcs = 0.0445;
        };
        class Gun02 {  //left inboard, M134
            station      = 1;
            arm[]        = {-0.310, -0.042, -0.650};
            roundMass    = 0.0275;
            roundMassDcs = 0.00958;
        };
        class Gun03 {  //right inboard, M134
            station      = 3;
            arm[]        = {0.310, -0.042, -0.650};
            roundMass    = 0.0275;
            roundMassDcs = 0.00958;
        };
        class Gun04 {  //right outboard, GAU-19
            station      = 4;
            arm[]        = {0.310, -0.042, -0.650};
            roundMass    = 0.150;
            roundMassDcs = 0.0445;
        };
    };

    //EQUIPMENT - parts the aircraft shows and hides that DCS does not weigh. The EFM says which are on, by their order here.
    numDcsEquipment = 1;
    class DcsEquipment {
        //The weapons plank with its M134 mounts, two empty 3,000 round cans, chutes, lugs and ejector racks: 198 lb. Dillon Aero's is 128
        //and "generally 70 pounds" under legacy systems (MCAS-500 brochure, 2017), so 198 for the AH-6J's (the user, 2026-12-25).
        //FS 97.97, the user's. Its height, just over the pylons, is an estimate. TODO(AH6J): the AH-6J's own weight.
        class Equipment01 {
            mass  = 89.8;
            arm[] = {0.000, 0.052, -0.950};
        };
    };
