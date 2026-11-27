/* ----------------------------------------------------------------------------
Function: configParse

Description:
    Reads preprocessed declarations into classes, properties and arrays.

    Reads what the packs use: classes, a class inheriting another, numbers,
    text with or without quotes, and arrays inside arrays. delete and [] +=
    stop with an error rather than being read wrongly.

Parameters:
    text    - The preprocessed text, from configPreprocess [String]
    origins - The file and line of each line of text [Array]
    config  - Receives everything the text declares [Config]
    error   - Receives the file, line and reason where it cannot be read [String]

Returns:
    True when the text was read
---------------------------------------------------------------------------- */
#include "functions/config/config.h"

#include <algorithm>
#include <charconv>

namespace bmkhs {
namespace {

struct Parser {
    const std::string& text;
    const std::vector<ConfigOrigin>& origins;
    size_t position = 0;
    std::vector<const Config*> scopes;      //the classes being read, outermost first
    std::string error;
};

bool isNameChar(char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; }

std::string trim(std::string_view s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.remove_prefix(1);
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back())))  s.remove_suffix(1);
    return std::string(s);
}

bool atEnd(const Parser& p) { return p.position >= p.text.size(); }
char peek(const Parser& p)  { return atEnd(p) ? '\0' : p.text[p.position]; }

void skipSpace(Parser& p) {
    while (!atEnd(p) && std::isspace(static_cast<unsigned char>(p.text[p.position]))) ++p.position;
}

//The error, with the file and line the parser has reached
bool fail(Parser& p, const std::string& what) {
    const size_t reached = std::min(p.position, p.text.size());
    const size_t line = static_cast<size_t>(std::count(p.text.begin(), p.text.begin() + reached, '\n'));
    if (line < p.origins.size()) {
        p.error = p.origins[line].file + "(" + std::to_string(p.origins[line].line) + "): " + what;
    } else if (!p.origins.empty()) {
        p.error = p.origins.back().file + "(" + std::to_string(p.origins.back().line) + "): " + what;
    } else {
        p.error = what;
    }
    return false;
}

//The same, at the end of what was just read rather than at whatever follows it
bool failAt(Parser& p, size_t position, const std::string& what) {
    p.position = position;
    return fail(p, what);
}

bool readName(Parser& p, std::string& name) {
    skipSpace(p);
    const size_t start = p.position;
    while (!atEnd(p) && isNameChar(p.text[p.position])) ++p.position;
    name = p.text.substr(start, p.position - start);
    return !name.empty();
}

//Text in quotes. A doubled quote is a quote inside it.
bool readQuoted(Parser& p, std::string& out) {
    const size_t open = p.position++;
    for (;;) {
        if (atEnd(p) || p.text[p.position] == '\n') return failAt(p, open, "text is not closed with a quote");
        const char c = p.text[p.position++];
        if (c != '"') { out.push_back(c); continue; }
        if (peek(p) != '"') return true;
        out.push_back('"');
        ++p.position;
    }
}

bool readNumber(std::string_view raw, double& number) {
    if (!raw.empty() && raw.front() == '+') {
        raw.remove_prefix(1);
        if (!raw.empty() && raw.front() == '-') return false;
    }
    //Digits only - "inf" and "nan" are text here, not numbers
    const size_t digit = (!raw.empty() && raw.front() == '-') ? 1 : 0;
    if (digit >= raw.size() || !(std::isdigit(static_cast<unsigned char>(raw[digit])) || raw[digit] == '.')) return false;
    const char* end = raw.data() + raw.size();
    const std::from_chars_result result = std::from_chars(raw.data(), end, number);
    return result.ec == std::errc() && result.ptr == end;
}

//Unquoted: a number where it reads as one, otherwise text
ConfigValue unquoted(const std::string& raw) {
    ConfigValue value;
    double number = 0.0;
    if (readNumber(raw, number)) value.value = number;
    else value.value = raw;
    return value;
}

bool readArray(Parser& p, ConfigArray& array) {
    const size_t open = p.position++;
    for (;;) {
        skipSpace(p);
        if (atEnd(p)) return failAt(p, open, "an array is not closed");
        if (peek(p) == '}') { ++p.position; return true; }

        ConfigValue entry;
        if (peek(p) == '{') {
            ConfigArray inner;
            if (!readArray(p, inner)) return false;
            entry.value = std::move(inner);
        } else if (peek(p) == '"') {
            std::string quoted;
            if (!readQuoted(p, quoted)) return false;
            entry.value = std::move(quoted);
        } else {
            const size_t start = p.position;
            while (!atEnd(p) && std::string_view(",{};").find(p.text[p.position]) == std::string_view::npos) ++p.position;
            const std::string raw = trim(std::string_view(p.text).substr(start, p.position - start));
            if (raw.empty()) return failAt(p, start, "an array has an empty entry");
            entry = unquoted(raw);
        }
        array.push_back(std::move(entry));

        const size_t end = p.position;
        skipSpace(p);
        if (peek(p) == ',') { ++p.position; continue; }
        if (peek(p) == '}') { ++p.position; return true; }
        return failAt(p, end, "expected , or } in an array");
    }
}

bool declared(const Config& config, std::string_view name) {
    for (const ConfigProperty& property : config.properties) {
        if (configSameName(property.name, name)) return true;
    }
    for (const std::unique_ptr<Config>& child : config.classes) {
        if (configSameName(child->name, name)) return true;
    }
    return false;
}

//The class a new class names as its parent: the nearest one in reach of where it is declared
const Config* findParent(const Parser& p, std::string_view name) {
    for (auto scope = p.scopes.rbegin(); scope != p.scopes.rend(); ++scope) {
        if (const Config* found = configClass(**scope, name)) return found;
    }
    return nullptr;
}

bool readBody(Parser& p, Config& config);

bool readClass(Parser& p, Config& config) {
    std::string name;
    if (!readName(p, name)) return fail(p, "class has no name");
    skipSpace(p);
    if (peek(p) == ';') { ++p.position; return true; }     //declared elsewhere - nothing to read

    const Config* parent = nullptr;
    if (peek(p) == ':') {
        ++p.position;
        std::string parentName;
        if (!readName(p, parentName)) return fail(p, "class " + name + " names no parent after :");
        parent = findParent(p, parentName);
        if (!parent) return fail(p, "class " + name + " inherits " + parentName + ", which is not declared before it");
        skipSpace(p);
    }
    if (peek(p) != '{') return fail(p, "expected { after class " + name);
    if (declared(config, name)) return fail(p, name + " is declared twice");
    ++p.position;

    config.classes.push_back(std::make_unique<Config>());
    Config& child = *config.classes.back();
    child.name = name;
    child.parent = parent;
    if (!readBody(p, child)) return false;

    ++p.position;   //the closing }
    const size_t end = p.position;
    skipSpace(p);
    if (peek(p) != ';') return failAt(p, end, "expected ; after class " + name);
    ++p.position;
    return true;
}

bool readProperty(Parser& p, Config& config, const std::string& name) {
    skipSpace(p);
    bool array = false;
    if (peek(p) == '[') {
        ++p.position;
        skipSpace(p);
        if (peek(p) != ']') return fail(p, "expected ] after " + name + "[");
        ++p.position;
        skipSpace(p);
        array = true;
    }
    if (p.text.compare(p.position, 2, "+=") == 0) return fail(p, name + "[] += is not read");
    if (peek(p) != '=') return fail(p, "expected = after " + name);
    ++p.position;
    skipSpace(p);

    ConfigValue value;
    if (array) {
        if (peek(p) != '{') return fail(p, name + "[] needs { } after =");
        ConfigArray entries;
        if (!readArray(p, entries)) return false;
        value.value = std::move(entries);
    } else if (peek(p) == '"') {
        std::string quoted;
        if (!readQuoted(p, quoted)) return false;
        value.value = std::move(quoted);
    } else {
        const size_t start = p.position;
        while (!atEnd(p) && std::string_view(";}\n").find(p.text[p.position]) == std::string_view::npos) ++p.position;
        const std::string raw = trim(std::string_view(p.text).substr(start, p.position - start));
        if (raw.empty()) return failAt(p, start, name + " has no value");
        value = unquoted(raw);
    }

    const size_t end = p.position;
    skipSpace(p);
    if (peek(p) != ';') return failAt(p, end, "expected ; after " + name);
    ++p.position;

    if (declared(config, name)) return failAt(p, end, name + " is declared twice");
    config.properties.push_back({name, std::move(value)});
    return true;
}

//Everything inside one class, up to its closing }. The whole text is the outermost.
bool readBody(Parser& p, Config& config) {
    const bool outermost = p.scopes.empty();
    p.scopes.push_back(&config);
    for (;;) {
        skipSpace(p);
        if (atEnd(p)) {
            if (!outermost) return fail(p, "class " + config.name + " is not closed with }");
            break;
        }
        if (peek(p) == '}') {
            if (outermost) return fail(p, "} closes no class");
            break;
        }
        std::string name;
        if (!readName(p, name)) return fail(p, std::string("unexpected ") + peek(p));
        if (name == "class") {
            if (!readClass(p, config)) return false;
        } else if (name == "delete") {
            return fail(p, "delete is not read");
        } else {
            if (!readProperty(p, config, name)) return false;
        }
    }
    p.scopes.pop_back();
    return true;
}

}

bool configParse(const std::string& text, const std::vector<ConfigOrigin>& origins, Config& config, std::string& error) {
    config = Config{};

    Parser p{text, origins};
    const bool read = readBody(p, config);
    error = p.error;
    return read;
}

}
