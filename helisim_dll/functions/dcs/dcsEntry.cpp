/* ----------------------------------------------------------------------------
Function: dcsEntry

Description:
    What DCS has given the entry: its frame, as each EFM API call brings it,
    and the binds. One, as DCS runs one EFM aircraft.

Parameters:
    None

Returns:
    The entry's state
---------------------------------------------------------------------------- */
#include "functions/dcs/dcs.h"

namespace bmkhs {

Dcs& dcsEntry() {
    static Dcs dcs;
    return dcs;
}

}
