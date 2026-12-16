#ifndef BMKHS_HELISIM_DLL_CONFIG_H
#define BMKHS_HELISIM_DLL_CONFIG_H

#include <array>
#include <cctype>
#include <cstddef>
#include <memory>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace bmkhs {

struct ConfigValue;
using ConfigArray = std::vector<ConfigValue>;

//What a property holds - a number, text, or an array of either
struct ConfigValue {
    std::variant<double, std::string, ConfigArray> value;
};

struct ConfigProperty {
    std::string name;
    ConfigValue value;
};

//A class as declared - its properties and classes in the order written
struct Config {
    std::string name;
    const Config* parent = nullptr;     //the class it inherits from
    std::vector<ConfigProperty> properties;
    std::vector<std::unique_ptr<Config>> classes;
};

//The file's name and the line a line of preprocessed text was written on
struct ConfigOrigin {
    std::string file;
    int line = 0;
};

bool configPreprocess(const std::string& path, std::string& text, std::vector<ConfigOrigin>& origins, std::string& error);
bool configParse(const std::string& text, const std::vector<ConfigOrigin>& origins, Config& config, std::string& error);
bool configRead(const std::string& path, Config& config, std::string& error);

const ConfigValue* configProperty(const Config& config, std::string_view name);
const Config* configClass(const Config& config, std::string_view name);

//Class and property names match without regard to case
inline bool configSameName(std::string_view a, std::string_view b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) return false;
    }
    return true;
}

//getNumber, getText and getArray give 0, "" and an empty array where the property is not declared
inline double getNumber(const Config& config, std::string_view name) {
    const ConfigValue* property = configProperty(config, name);
    const double* number = property ? std::get_if<double>(&property->value) : nullptr;
    return number ? *number : 0.0;
}

inline const std::string& getText(const Config& config, std::string_view name) {
    static const std::string none;
    const ConfigValue* property = configProperty(config, name);
    const std::string* text = property ? std::get_if<std::string>(&property->value) : nullptr;
    return text ? *text : none;
}

inline const ConfigArray& getArray(const Config& config, std::string_view name) {
    static const ConfigArray none;
    const ConfigValue* property = configProperty(config, name);
    const ConfigArray* array = property ? std::get_if<ConfigArray>(&property->value) : nullptr;
    return array ? *array : none;
}

inline bool isNumber(const Config& config, std::string_view name) {
    const ConfigValue* property = configProperty(config, name);
    return property && std::holds_alternative<double>(property->value);
}

inline bool isText(const Config& config, std::string_view name) {
    const ConfigValue* property = configProperty(config, name);
    return property && std::holds_alternative<std::string>(property->value);
}

inline bool isArray(const Config& config, std::string_view name) {
    const ConfigValue* property = configProperty(config, name);
    return property && std::holds_alternative<ConfigArray>(property->value);
}

inline bool isClass(const Config& config, std::string_view name) {
    return configClass(config, name) != nullptr;
}

//config >> "name", to read on from: the class, or an empty one where it is not declared - so what is
//read from it is 0, "" and an empty array, as from SQF's configNull
inline const Config& configPath(const Config& config, std::string_view name) {
    static const Config null;
    const Config* found = configClass(config, name);
    return found ? *found : null;
}

//An array's numbers. An entry that is not a number reads as 0.
inline std::vector<double> configNumbers(const ConfigArray& array) {
    std::vector<double> numbers;
    numbers.reserve(array.size());
    for (const ConfigValue& entry : array) {
        const double* number = std::get_if<double>(&entry.value);
        numbers.push_back(number ? *number : 0.0);
    }
    return numbers;
}

//An array of rows of numbers, each N wide - a table. A short row is filled out with 0.
template <std::size_t N>
std::vector<std::array<double, N>> configRows(const ConfigArray& array) {
    std::vector<std::array<double, N>> rows;
    rows.reserve(array.size());
    for (const ConfigValue& entry : array) {
        std::array<double, N> row{};
        if (const ConfigArray* cells = std::get_if<ConfigArray>(&entry.value)) {
            for (std::size_t i = 0; i < N && i < cells->size(); ++i) {
                const double* number = std::get_if<double>(&(*cells)[i].value);
                row[i] = number ? *number : 0.0;
            }
        }
        rows.push_back(row);
    }
    return rows;
}

}

#endif
