/* ----------------------------------------------------------------------------
Function: armaArray

Description:
    Arma's text for an array, as an array: numbers, strings and arrays inside
    it. true is 1 and false 0. armaNumbers reads one of numbers alone, faster.

Parameters:
    text - As Arma wrote it [String]

Returns:
    The array
---------------------------------------------------------------------------- */
#include "functions/arma/arma.h"

#include <charconv>
#include <cstring>

namespace bmkhs {

namespace {

//From just past a [, to just past its ]
ConfigArray read(const char*& at, const char* end) {
    ConfigArray array;
    while (at < end) {
        const char c = *at;
        if (c == ']') { ++at; break; }
        if (c == '[') {
            ++at;
            array.push_back({read(at, end)});
        } else if (c == '"') {
            std::string text;
            for (++at; at < end; ++at) {
                if (*at == '"') {
                    if (at + 1 < end && at[1] == '"') ++at;
                    else break;
                }
                text.push_back(*at);
            }
            ++at;
            array.push_back({std::move(text)});
        } else if (c == 't' || c == 'f') {
            array.push_back({c == 't' ? 1.0 : 0.0});
            while (at < end && *at >= 'a' && *at <= 'z') ++at;
        } else {
            double number = 0.0;
            const std::from_chars_result result = std::from_chars(at, end, number);
            if (result.ec == std::errc()) {
                array.push_back({number});
                at = result.ptr;
            } else {
                ++at;
            }
        }
    }
    return array;
}

}

ConfigArray armaArray(const char* text) {
    const char* at = text;
    const char* const end = text + std::strlen(text);
    if (at < end && *at == '[') ++at;
    return read(at, end);
}

}