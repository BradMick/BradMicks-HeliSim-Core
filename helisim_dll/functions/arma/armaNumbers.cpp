/* ----------------------------------------------------------------------------
Function: armaNumbers, armaText

Description:
    Reads Arma's text for a value. armaNumbers takes an array, nested or not, as
    the numbers in it in order, true as 1 and false as 0. armaText takes the
    quotes off a string: a doubled one inside it is one.

Parameters:
    text - As Arma wrote it [String]

Returns:
    The numbers, or the string
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"

#include <charconv>
#include <cstring>

namespace bmkhs {

std::vector<double> armaNumbers(const char* text) {
    std::vector<double> numbers;
    numbers.reserve(96);
    const char* const end = text + std::strlen(text);
    for (const char* at = text; at < end;) {
        if (*at == 't' || *at == 'f') {
            numbers.push_back(*at == 't' ? 1.0 : 0.0);
            while (at < end && *at >= 'a' && *at <= 'z') ++at;
            continue;
        }
        double number = 0.0;
        const std::from_chars_result read = std::from_chars(at, end, number);
        if (read.ec == std::errc()) {
            numbers.push_back(number);
            at = read.ptr;
        } else {
            ++at;
        }
    }
    return numbers;
}

std::string armaText(const char* text) {
    std::string out;
    const char* at = (*text == '"') ? text + 1 : text;
    for (; *at; ++at) {
        if (*at == '"') {
            if (at[1] != '"') break;
            ++at;
        }
        out.push_back(*at);
    }
    return out;
}

}
