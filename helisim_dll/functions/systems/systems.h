#ifndef BMKHS_HELISIM_DLL_SYSTEMS_H
#define BMKHS_HELISIM_DLL_SYSTEMS_H

#include "functions/config/config.h"
#include "functions/var/var.h"

#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

namespace bmkhs {

struct Heli;

//What a component puts where. See components.hpp for what each field means.
struct SystemOutput {
    std::string circuit;
    double ratio = 1.0;                 //of the component's own value
    double nominal = 0.0;               //a fixed value instead, over 0
    std::string disengageOn;            //the circuit a clutch watches
    double disengageAt = 0.0;
};

//One member of a declared producer or converter: a pump, a generator, the APU, a rectifier, a gearbox
struct SystemComponent {
    std::string damageRole;
    std::string varName;                //what it publishes, numbered where the class has more than one member
    int index = 0;                      //which member
    ConfigArray gates;
    std::string drivenBy;               //the circuit that turns it
    double minDrive = 0.0;
    std::string input;                  //the circuit a converter takes from
    double minInput = 0.0;
    double ratio = 1.0;
    std::string requiresVar;            //the level it draws from
    double requiresAbove = 0.0;
    double nominal = 0.0;
    double rampRate = 0.0;              //per s; 0 is at once
    double increment = 0.0;             //a gauge's step
    bool networked = false;
    std::string stateVar;               //whether it is running
    double stateAbove = 0.0;
    std::string torqueFrom;
    std::string tqLimitsFrom;
    std::string tqLimitsSeFrom;
    std::vector<std::string> breaks;    //breaksOnFailure
    bool torqueSum = false;
    bool jitters = false;
    std::vector<std::string> damages;   //damagesHitpoints
    std::string fuelSource;
    std::string fuelTank;               //the variables of the tank it burns from; fuelVariables names it
    double fuelFlow = 0.0;              //kg/s
    std::vector<SystemOutput> outputs;

    std::vector<std::string> feeds;     //the circuits of its outputs, each once
    bool awake = false;                 //mid-transition: it runs next frame too
    double dmgLast = -1.0;              //the damage it last ran with
    bool queued = false;                //waiting in the walk
};

//A store: an accumulator, a battery, a reservoir
struct SystemStorage : SystemComponent {
    std::string chargeVar;              //its charge, 0 to 1
    std::string startOkVar;             //there was enough for the start it was asked for
    std::string rechargedBy;
    double minRecharge = 0.0;
    double stopBelow = 0.0;
    std::string startedBy;
    double startAbove = 0.0;
    double emerRate = 0.0;              //charge per s
    double leakRate = 0.0;
    double rechargeRate = 0.0;
    double leakStartDmg = 0.0;
    std::vector<std::string> drainedBy;
    bool drawn = false;                 //the start's draw has been taken
};

//A circuit that publishes whether it is up
struct SystemNamed {
    std::string varName;
    std::string circuit;
    double minValue = 0.0;
};

//What needs supply to work
struct SystemConsumer {
    struct Supply { std::string circuit; double threshold = 0.0; };
    std::string varName;
    bool needsAll = false;
    std::vector<Supply> circuits;
};

//A part rated for a torque
struct SystemTorqued {
    std::string varName;
    std::string damageRole;
    int index = 0;
    std::string damageVar;              //where Core keeps its damage, for a part with no hitpoint; else empty
    std::string torqueFrom;
    bool torqueSum = false;
    std::string tqLimitsFrom;
    std::string tqLimitsSeFrom;
    std::vector<std::string> breaks;
    std::vector<std::string> damages;
    bool jitters = false;
    std::vector<double> tqTimers;       //s in each tier
};

//What one component puts onto a circuit
struct SystemFeed {
    double value = 0.0;
    bool producer = true;               //a producer's or converter's; false, a store's
};

//The walk's own word for a component: its list and its place in it
enum class SystemKind { producer, converter, storage, control };
struct SystemRef {
    SystemKind kind = SystemKind::producer;
    int index = 0;
    bool operator==(const SystemRef&) const = default;
};

//A variable components are gated on
struct SystemWatcher {
    std::string name;
    std::optional<VarValue> last;       //at the last sweep; none until the first
    std::vector<SystemRef> refs;
};

//The aircraft's systems. systemsVariables seeds them, systemsComponents reads what the pack declares.
struct Systems {
    bool systemsInitialised = false;

    //Electrical - cold and dark. Without systems the buses come on with everything else when the aircraft wakes.
    bool battBusOn = false;
    bool acBusOn = false;
    bool dcBusOn = false;

    bool apuOn = false;                 //the APU is running
    bool apuOnLast = true;              //as last reported - the opposite of a cold start, so the first frame reports

    bool pneuAvail = true;              //bleed air, whatever is supplying it
    double priHydPsi = 0.0;
    double utilHydPsi = 0.0;

    bool rtrBrkStartLatch = false;      //the SQF's 0 and 1: a start begun with the rotor brake set
    bool engBleedAvail = false;         //a running engine is a bleed air source
    bool suppliedSeeded = false;        //fltCtrlsSupplied, tailRtrSupplied and tailRtrDriven are seeded once

    std::vector<SystemComponent> sysProducers;
    std::vector<SystemComponent> sysConverters;
    std::vector<SystemStorage> sysStorage;
    std::vector<SystemNamed> sysNamed;
    std::vector<SystemConsumer> sysConsumers;
    std::vector<SystemTorqued> sysTorqued;

    std::unordered_map<std::string, double> sysCircuits;    //what each circuit is carrying
    //Every feeder's share of a circuit, by the feeder's varName, kept so one that did not run still counts
    std::unordered_map<std::string, std::unordered_map<std::string, SystemFeed>> sysFeeds;
    std::unordered_map<std::string, double> sysProducerFeed;    //what a circuit has from anything but a store

    std::unordered_map<std::string, std::vector<SystemRef>> sysReaders;     //who reads each circuit
    std::vector<SystemWatcher> sysWatchers;
};

void systemsVariables(Heli& heli);
void systemsComponents(Heli& heli, const Config& config);
void systemsUpdate(Heli& heli);
void systemsSolve(Heli& heli, double deltaTime);
bool systemProducer(Heli& heli, int index, double deltaTime);
bool systemConverter(Heli& heli, int index);
bool systemStorage(Heli& heli, int index, double deltaTime, bool settle);
void systemConsumer(Heli& heli);
void systemCircuitState(Heli& heli);
bool systemCircuitFeed(Heli& heli, const std::string& circuit, const std::string& source, double value, bool producer = true);
double systemCircuit(const Heli& heli, const std::string& circuit);
void systemTorque(Heli& heli, double deltaTime);
void apu(Heli& heli, double deltaTime);
std::span<const BoundVar> systemsBound();

}

#endif
