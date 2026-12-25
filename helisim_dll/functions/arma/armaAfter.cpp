/* ----------------------------------------------------------------------------
Function: armaAfter

Description:
    What every call that moves the aircraft's state answers with, for the SQF's
    fn_dllApply: the hitpoints Core has damaged or repaired, the events for the
    pack, Arma's engine, and the variables that have changed.

Parameters:
    w  - The answer being written [Writer]
    id - The SQF's number for the aircraft [Number]

Returns:
    Nothing. Writes [damage, events, engine on: -1 as it is, places, changes]
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"
#include "functions/arma/armaWriter.h"
#include "functions/core/core.h"

namespace bmkhs {

void armaAfter(Writer& w, int id) {
    //Arma takes 10,240 bytes, and what follows the changes is short
    constexpr std::size_t LIMIT = 9800;

    Heli& heli = coreHeli(id);
    w.open();

    w.open();
    for (const DamageWrite& write : heli.damageWrites) {
        w.open();
        w.put(std::string_view(write.hitPoint));
        w.put(write.damage);
        w.close();
    }
    w.close();
    heli.damageWrites.clear();

    w.open();
    for (const Event& event : heli.events) {
        w.open();
        w.put(std::string_view(event.name));
        w.open();
        for (const VarValue& value : event.data) std::visit([&w](const auto& v) {
            if constexpr (std::is_same_v<std::decay_t<decltype(v)>, std::string>) w.put(std::string_view(v)); else w.put(v);
        }, value);
        w.close();
        w.close();
    }
    w.close();
    heli.events.clear();

    w.put(heli.engineOnWrite ? (*heli.engineOnWrite ? 1.0 : 0.0) : -1.0);
    heli.engineOnWrite.reset();

    armaChanges(w, id, LIMIT);
    w.close();
}

}