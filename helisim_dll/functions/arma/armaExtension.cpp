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

#include <cstring>
#include <exception>
#include <string_view>

namespace {

constexpr const char* VERSION = "1.6.2";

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

        std::string error;
        if (asked == "update" && argsCount == 2) {
            const std::string result = armaUpdate(static_cast<int>(number(0)), armaNumbers(args[1]));
            return answer(output, outputSize, result.empty() ? "The state is not what this DLL reads." : result, result.empty() ? 1 : 0);
        }
        if (asked == "flightModel" && argsCount == 2) {
            const std::string result = armaFlightModel(static_cast<int>(number(0)), armaNumbers(args[1]));
            return answer(output, outputSize, result.empty() ? "The state is not what this DLL reads." : result, result.empty() ? 1 : 0);
        }
        if (asked == "names") return answer(output, outputSize, armaNames(), 0);
        if (asked == "carryNames") return answer(output, outputSize, armaCarryNames(), 0);
        if (asked == "carryOut" && argsCount == 1) return answer(output, outputSize, armaCarryOut(static_cast<int>(number(0))), 0);
        if (asked == "control" && argsCount == 3) {
            inputControlHandle(static_cast<int>(number(0)), armaText(args[1]).c_str(), number(2) > 0.5);
            return answer(output, outputSize, "", 0);
        }
        if (asked == "settings" && argsCount == 1) {
            error = armaSettings(armaNumbers(args[0]));
        } else if (asked == "carryIn" && argsCount == 2) {
            error = armaCarryIn(static_cast<int>(number(0)), armaNumbers(args[1]));
        } else if (asked == "config" && argsCount == 6) {
            error = armaConfig(static_cast<int>(number(0)), armaNumbers(args[1]), armaNumbers(args[2]), number(3), number(4), armaText(args[5]));
        } else {
            error = "Not a function of this DLL, or not its arguments: " + std::string(asked);
        }
        return answer(output, outputSize, error, error.empty() ? 0 : 1);
    } catch (const std::exception& e) {
        return answer(output, outputSize, e.what(), 1);
    }
}
