/* ----------------------------------------------------------------------------
Function: armaNames, armaChanges, armaPublishAll

Description:
    What the SQF, the packs and the displays read of Core, as the aircraft's own
    variables. Each has a place in the aircraft's list, which armaNames gives, and
    armaChanges writes the ones that are not as they were last written.

    The list only grows: a variable first written in flight goes at its end.

Parameters:
    id    - The SQF's number for the aircraft [Number]
    from  - The first place wanted [Number]
    w     - The answer being written [Writer]
    limit - The answer's most bytes. What does not fit goes next time [Number]

Returns:
    armaNames   - [[name, kind], ...], as many as an answer holds. Kind 0 is a value only Core writes,
                  1 a variable a pack may write too, 2 a circuit [String]
    armaChanges - Nothing. Writes how many places there are, then [[place, value], ...]
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"
#include "functions/net/carry.h"

#include <unordered_map>
#include <unordered_set>

namespace bmkhs {

namespace {

//One place in an aircraft's list: a line of PUBLISHED, a group's carried state, a circuit, or a variable by name
struct Place {
    std::string name;
    bool circuit = false;
    const BoundVar* bound = nullptr;
    void (*write)(Writer& w, const Heli& h) = nullptr;
    void (*carry)(Carrier& c, Heli& h) = nullptr;
    std::string sent;
};

struct Publisher {
    std::vector<Place> places;
    std::unordered_set<std::string, VarHash, VarSame> names;
    std::size_t vars = 0;               //how many the aircraft had when the list was last made up

    void add(Place place) { if (names.insert(place.name).second) places.push_back(std::move(place)); }
};

std::unordered_map<int, Publisher> publishers;

void put(Writer& w, const VarValue& value) {
    if (const bool* truth = std::get_if<bool>(&value)) w.put(*truth);
    else if (const double* number = std::get_if<double>(&value)) w.put(*number);
    else w.put(std::string_view(std::get<std::string>(value)));
}

Publisher& publisher(int id, Heli& heli) {
    Publisher& list = publishers[id];
    if (list.places.empty()) {
        for (const Published& published : armaPublished()) list.add({.name = published.name, .write = published.write});
        for (const std::span<const Carried> group : {damageCarried(), suspensionCarried()}) {
            for (const Carried& carried : group) list.add({.name = carried.name, .carry = carried.carry});
        }
        for (const auto& [name, value] : heli.systems.sysCircuits) list.add({.name = name, .circuit = true});
        for (const BoundVar* bound : varBoundAll()) list.add({.name = bound->name, .bound = bound});
    }
    if (list.vars != heli.vars.size()) {
        list.vars = heli.vars.size();
        for (const auto& [name, var] : heli.vars) list.add({.name = name});
    }
    return list;
}

}

void armaPublishAll(int id) {
    publishers.erase(id);
}

std::string armaNames(int id, std::size_t from) {
    Publisher& list = publisher(id, coreHeli(id));
    Writer w;
    w.open();
    for (std::size_t i = from; i < list.places.size() && w.text.size() < 9000; ++i) {
        w.open();
        w.put(std::string_view(list.places[i].name));
        const Place& place = list.places[i];
        w.put(place.circuit ? 2.0 : (place.write || place.carry) ? 0.0 : 1.0);
        w.close();
    }
    w.close();
    return w.text;
}

void armaChanges(Writer& w, int id, std::size_t limit) {
    Heli& heli      = coreHeli(id);
    Publisher& list = publisher(id, heli);
    w.put(static_cast<double>(list.places.size()));
    w.open();
    for (std::size_t i = 0; i < list.places.size(); ++i) {
        Place& place = list.places[i];
        Writer value;
        if (place.write) {
            place.write(value, heli);
        } else if (place.carry) {
            Carrier c{.out = &value};
            place.carry(c, heli);
        } else if (place.circuit) {
            value.put(systemCircuit(heli, place.name));
        } else if (place.bound) {
            put(value, place.bound->get(heli));
        } else if (const auto var = heli.vars.find(place.name); var != heli.vars.end()) {
            put(value, var->second.value);
        }
        if (value.text.empty() || value.text == place.sent) continue;
        if (w.text.size() + value.text.size() + 24 > limit) continue;
        w.text += (w.text.back() == '[') ? "[" : ",[";
        w.text += std::to_string(i);
        w.text += ',';
        w.text += value.text;
        w.text += ']';
        place.sent = std::move(value.text);
    }
    w.close();
}

}