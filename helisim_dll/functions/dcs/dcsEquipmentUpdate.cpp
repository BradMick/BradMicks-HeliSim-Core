/* ----------------------------------------------------------------------------
Function: dcsEquipmentUpdate

Description:
    The fitted parts' weight, each at its own place while the aircraft shows it.

Parameters:
    heli - The helicopter [Heli]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/frame/frame.h"

namespace bmkhs {

void dcsEquipmentUpdate(Heli& heli) {
    Dcs& dcs = dcsEntry();
    const std::vector<DcsEquipment>& equipment = heli.dcsPack.equipment;
    for (std::size_t i = 0; i < equipment.size(); ++i) {
        DcsLoad& load = dcs.equipment[i];
        load.mass     = dcs.equipmentFitted[i] ? equipment[i].mass : 0.0;
        load.position = frameFromCore(Game::dcs, Axes::model, Quantity::vector, equipment[i].arm);
    }
}

}