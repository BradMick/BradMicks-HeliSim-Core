/* ----------------------------------------------------------------------------
Function: RVExtensionVersion, RVExtension, RVExtensionArgs

Description:
    What Arma calls: its extension interface. RVExtensionArgs hands each function
    to its arma* function (arma.h). Nothing thrown reaches Arma.

Parameters:
    output     - Filled: the answer, closed with a 0 [String]
    outputSize - How much it holds, 10240 [Number]
    function   - What is asked [String]
    args       - Its arguments, each as text [Array]
    argsCount  - How many [Number]

Returns:
    RVExtensionArgs: 0, or 1 where output is an error [Number]
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/arma/arma.h"
#include "functions/arma/armaWriter.h"
#include "functions/core/core.h"
#include "functions/net/net.h"

#include <cstring>
#include <exception>
#include <string_view>

namespace {

constexpr const char* VERSION = "1.7.0";

int answer(char* output, unsigned int outputSize, const std::string& text, int code) {
    if (text.size() + 1 > outputSize) return answer(output, outputSize, "The answer is too long for Arma.", 1);
    std::memcpy(output, text.c_str(), text.size() + 1);
    return code;
}

}

extern "C" __declspec(dllexport) void __stdcall RVExtensionVersion(char* output, unsigned int outputSize) {
    answer(output, outputSize, VERSION, 0);
}

extern "C" __declspec(dllexport) void __stdcall RVExtension(char* output, unsigned int outputSize, const char*) {
    answer(output, outputSize, VERSION, 0);
}

extern "C" __declspec(dllexport) int __stdcall RVExtensionArgs(char* output, unsigned int outputSize, const char* function,
    const char** args, unsigned int argsCount) {
    using namespace bmkhs;
    try {
        const std::string_view asked = function;
        const auto number = [&](unsigned int i) {
            const std::vector<double> numbers = armaNumbers(args[i]);
            return numbers.empty() ? 0.0 : numbers[0];
        };

        const int id = argsCount > 0 ? static_cast<int>(number(0)) : 0;
        //What it did, then all that came of it
        const auto after = [&](bool did) {
            Writer w;
            w.open();
            w.put(did);
            armaAfter(w, id);
            w.close();
            return answer(output, outputSize, w.text, 0);
        };

        std::string error;
        if (asked == "update" && argsCount == 2) {
            const std::string result = armaUpdate(id, armaNumbers(args[1]));
            return answer(output, outputSize, result.empty() ? "The state is not what this DLL reads." : result, result.empty() ? 1 : 0);
        }
        if (asked == "names" && argsCount == 2) return answer(output, outputSize, armaNames(id, static_cast<std::size_t>(number(1))), 0);
        if (asked == "carryNames") return answer(output, outputSize, armaCarryNames(), 0);
        if (asked == "carryOut" && argsCount == 1) return answer(output, outputSize, armaCarryOut(id), 0);
        if (asked == "control" && argsCount == 3) {
            inputControlHandle(id, armaText(args[1]).c_str(), number(2) > 0.5);
            return after(true);
        }
        if (asked == "controlSet" && argsCount == 4) {
            const std::string name = armaText(args[1]);
            const int position     = static_cast<int>(number(2));
            return after(number(3) > 0.5 ? controlStep(coreHeli(id), name, position) : controlSet(coreHeli(id), name, position));
        }
        if (asked == "analog" && argsCount == 3) {
            inputAnalogHandler(id, armaText(args[1]).c_str(), number(2));
            return after(true);
        }
        if (asked == "fuelSet" && argsCount == 2) {
            coreHeli(id).sim.fuel = number(1);
            fuelSet(coreHeli(id));
            return after(true);
        }
        //Arma keeps the DLL loaded into the next mission, where the numbers start again: nothing of the last aircraft's stays
        if (asked == "new" && argsCount == 1) { coreHeli(id) = Heli{}; return answer(output, outputSize, "", 0); }
        if (asked == "load" && argsCount == 2) { armaLoad(id, armaArray(args[1])); return answer(output, outputSize, "", 0); }
        if (asked == "damage" && argsCount == 2) { armaDamage(id, armaArray(args[1])); return answer(output, outputSize, "", 0); }
        if (asked == "vars" && argsCount == 2) { armaVars(id, armaArray(args[1])); return answer(output, outputSize, "", 0); }
        if (asked == "limits" && argsCount == 2) { armaLimits(id, armaArray(args[1])); return answer(output, outputSize, "", 0); }
        if (asked == "waypoint" && argsCount == 2) {
            //A map position in its whole meters and the rest, or none
            const std::vector<double> at = armaNumbers(args[1]);
            std::optional<Vec3>& waypoint = coreHeli(id).fmc.fdWaypoint;
            if (at.size() == 6) waypoint = Vec3{at[0] + at[3], at[1] + at[4], at[2] + at[5]};
            else waypoint.reset();
            return answer(output, outputSize, "", 0);
        }
        if (asked == "netSend" && argsCount == 1) {
            std::vector<std::uint8_t> packet(4096);
            packet.resize(static_cast<std::size_t>(coreNetSend(id, packet.data(), static_cast<int>(packet.size()))));
            return answer(output, outputSize, netToText(packet), packet.empty() ? 1 : 0);
        }
        if (asked == "netReceive" && argsCount == 2) {
            const std::vector<std::uint8_t> packet = netFromText(armaText(args[1]));
            return after(coreNetReceive(id, packet.data(), static_cast<int>(packet.size())));
        }
        if (asked == "settings" && argsCount == 1) {
            error = armaSettings(armaNumbers(args[0]));
        } else if (asked == "carryIn" && argsCount == 2) {
            error = armaCarryIn(id, armaNumbers(args[1]));
        } else if (asked == "config" && argsCount == 7) {
            error = armaConfig(id, armaNumbers(args[1]), armaNumbers(args[2]), number(3), number(4), armaArray(args[5]), armaText(args[6]));
        } else {
            error = "Not a function of this DLL, or not its arguments: " + std::string(asked);
        }
        return answer(output, outputSize, error, error.empty() ? 0 : 1);
    } catch (const std::exception& e) {
        return answer(output, outputSize, e.what(), 1);
    }
}
