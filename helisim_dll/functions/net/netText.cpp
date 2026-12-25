/* ----------------------------------------------------------------------------
Function: netToText, netFromText

Description:
    The packet as plain letters, six bits to each, and back. Arma hands an
    extension's answer over and publishes a variable as text only. DCS takes
    the bytes as they are.

Parameters:
    bytes - The packet [Array]
    text  - The same as letters [String]

Returns:
    The other of the two
---------------------------------------------------------------------------- */
#include "functions/net/net.h"

#include <string_view>

namespace bmkhs {

namespace {

constexpr std::string_view LETTERS = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+-";

}

std::string netToText(const std::vector<std::uint8_t>& bytes) {
    NetBits net{.bytes = bytes, .reading = true};
    std::string text;
    const std::size_t total = bytes.size() * 8;
    text.reserve((total + 5) / 6);
    while (net.at < total) {
        std::uint32_t six = 0;
        net.bits(six, static_cast<int>(std::min<std::size_t>(6, total - net.at)));
        text += LETTERS[six];
    }
    return text;
}

std::vector<std::uint8_t> netFromText(const std::string& text) {
    NetBits net;
    for (const char letter : text) {
        const std::size_t place = LETTERS.find(letter);
        if (place == std::string_view::npos) return {};
        std::uint32_t six = static_cast<std::uint32_t>(place);
        net.bits(six, 6);
    }
    net.bytes.resize(text.size() * 6 / 8);
    return net.bytes;
}

}