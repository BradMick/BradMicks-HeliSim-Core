#ifndef BMKHS_HELISIM_DLL_ARMA_H
#define BMKHS_HELISIM_DLL_ARMA_H

#include "functions/config/config.h"

#include <cstddef>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bmkhs {

struct Heli;
struct Writer;

/* ----------------------------------------------------------------------------
The Arma entry. Core's SQF calls the DLL with callExtension (functions/dll):
  config     - [id, state, boundingCenter, sunrise, sunset, damage points, declarations] a new aircraft
  settings   - Core's settings, when one changes
  names      - [id, from] the variables Core publishes, by place
  update     - [id, state] one frame. Returns what the SQF writes to the aircraft
  load, damage, vars, limits, waypoint - [id, ...] what the DLL is told when it changes
  control    - [id, action, pressed] a flight control action
  controlSet - [id, control, position, step] a cockpit control moved
  analog     - [id, action, value] a flight director target set, as a fraction of its range
  fuelSet    - [id, fraction] the aircraft refuelled to Arma's fuel
  carryNames, carryOut, carryIn - what goes over when the player switches Core in flight
  netSend, netReceive - [id], [id, packet] the owner's packet for the other machines
state is fn_dllState's array, read in armaState. Every number is text both ways.
---------------------------------------------------------------------------- */

//Arma's text for an array, number or boolean, as the numbers in it in order: true is 1
std::vector<double> armaNumbers(const char* text);
//Arma's text for a string, its quotes off
std::string armaText(const char* text);

bool armaState(Heli& heli, const std::vector<double>& state);
std::string armaConfig(int id, const std::vector<double>& state, const std::vector<double>& boundingCenter,
    double sunrise, double sunset, const ConfigArray& damagePoints, const std::string& declarations);
std::string armaSettings(const std::vector<double>& settings);
std::string armaUpdate(int id, const std::vector<double>& state);

//A line of what the SQF reads of Core that is no variable of its own here - armaUpdate's PUBLISHED
struct Published {
    const char* name;
    void (*write)(Writer& w, const Heli& h);
};
std::span<const Published> armaPublished();
std::string armaNames(int id, std::size_t from);
void armaChanges(Writer& w, int id, std::size_t limit);
void armaPublishAll(int id);
void armaAfter(Writer& w, int id);

ConfigArray armaArray(const char* text);
void armaLoad(int id, const ConfigArray& given);
void armaDamage(int id, const ConfigArray& given);
void armaVars(int id, const ConfigArray& given);
void armaLimits(int id, const ConfigArray& given);
std::string armaCarryNames();
std::string armaCarryOut(int id);
std::string armaCarryIn(int id, const std::vector<double>& state);

}

#endif
