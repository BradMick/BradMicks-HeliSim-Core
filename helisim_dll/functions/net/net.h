#ifndef BMKHS_HELISIM_DLL_NET_H
#define BMKHS_HELISIM_DLL_NET_H

#include "functions/math/math.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace bmkhs {

struct Heli;

//The packet, bit by bit: a truth is one bit, a choice as many as it has places for, a number as many as its range
//and step need. The one list (netState) goes through this both ways, so what is read is what was written.
struct NetBits {
    std::vector<std::uint8_t> bytes;
    std::size_t at = 0;                 //in bits
    bool reading = false;
    bool intact = true;                 //false once a read has gone past the end

    void bits(std::uint32_t& value, int count) {
        if (reading) {
            value = 0;
            if (at + static_cast<std::size_t>(count) > bytes.size() * 8) { intact = false; return; }
            for (int i = 0; i < count; ++i, ++at) value |= static_cast<std::uint32_t>((bytes[at / 8] >> (at % 8)) & 1u) << i;
            return;
        }
        for (int i = 0; i < count; ++i, ++at) {
            if (at / 8 >= bytes.size()) bytes.push_back(0);
            bytes[at / 8] |= static_cast<std::uint8_t>(((value >> i) & 1u) << (at % 8));
        }
    }
    void truth(bool& v) {
        std::uint32_t bit = v ? 1u : 0u;
        bits(bit, 1);
        if (reading && intact) v = bit != 0;
    }
    //One of count places
    template <typename Enum>
    void choice(Enum& v, int count) {
        std::uint32_t place = static_cast<std::uint32_t>(v);
        bits(place, std::bit_width(static_cast<std::uint32_t>(count - 1)));
        if (reading && intact && place < static_cast<std::uint32_t>(count)) v = static_cast<Enum>(place);
    }
    //A whole float, 32 bits
    void whole(double& v) {
        std::uint32_t raw = std::bit_cast<std::uint32_t>(static_cast<float>(v));
        bits(raw, 32);
        if (reading && intact) v = std::bit_cast<float>(raw);
    }
    //A number to the nearest step. One outside the range goes whole, so nothing is ever cut off: the first bit says which.
    void number(double& v, double low, double high, double step) {
        const double steps = std::ceil((high - low) / step);
        bool outside       = !(v >= low && v <= high);
        truth(outside);
        if (outside) { whole(v); return; }
        std::uint32_t place = reading ? 0u : static_cast<std::uint32_t>(std::lround((v - low) / step));
        bits(place, std::bit_width(static_cast<std::uint32_t>(steps)));
        if (reading && intact) v = low + (place * step);
    }
    void vector(Vec3& v, double top, double step) {
        number(v.x, -top, top, step);
        number(v.y, -top, top, step);
        number(v.z, -top, top, step);
    }
    void text(std::string& v) {
        std::uint32_t length = static_cast<std::uint32_t>(std::min<std::size_t>(v.size(), 63));
        bits(length, 6);
        if (reading) v.assign(intact ? length : 0, ' ');
        for (std::uint32_t i = 0; i < length && intact; ++i) {
            std::uint32_t letter = static_cast<std::uint8_t>(v[i]);
            bits(letter, 8);
            if (reading) v[i] = static_cast<char>(letter);
        }
    }
};

void netState(NetBits& net, Heli& heli);
void netNamesMake(Heli& heli);

//The packet as text, six bits to a letter, for a sim that sends only text
std::string netToText(const std::vector<std::uint8_t>& bytes);
std::vector<std::uint8_t> netFromText(const std::string& text);

}

#endif