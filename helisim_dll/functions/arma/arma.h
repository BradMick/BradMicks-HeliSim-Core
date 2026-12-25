#ifndef BMKHS_HELISIM_DLL_ARMA_H
#define BMKHS_HELISIM_DLL_ARMA_H

#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

/* ----------------------------------------------------------------------------
The Arma entry. Core's SQF calls the DLL with callExtension (functions/dll):
  config   - [id, state, boundingCenter, sunrise, sunset, declarations] a new aircraft
  settings - Core's settings, when one changes
  control  - [id, action, pressed] a flight control action
  names    - the variables update's values are for, in order
  update   - [id, state] one frame. Returns what the SQF writes to the aircraft
  flightModel - [id, state] the rotors, fuselage and wings alone. Returns their force
  carryNames, carryOut, carryIn - what goes over when the player switches Core in flight
state is fn_dllState's array, read in armaState. Every number is text both ways.
---------------------------------------------------------------------------- */

//Arma's text for an array, number or boolean, as the numbers in it in order: true is 1
std::vector<double> armaNumbers(const char* text);
//Arma's text for a string, its quotes off
std::string armaText(const char* text);

bool armaState(Heli& heli, const std::vector<double>& state);
std::string armaConfig(int id, const std::vector<double>& state, const std::vector<double>& boundingCenter,
    double sunrise, double sunset, const std::string& declarations);
std::string armaSettings(const std::vector<double>& settings);
std::string armaNames();
std::string armaUpdate(int id, const std::vector<double>& state);
std::string armaFlightModel(int id, const std::vector<double>& state);
std::string armaCarryNames();
std::string armaCarryOut(int id);
std::string armaCarryIn(int id, const std::vector<double>& state);

}

#endif
