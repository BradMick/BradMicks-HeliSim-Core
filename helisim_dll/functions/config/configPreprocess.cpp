/* ----------------------------------------------------------------------------
Function: configPreprocess

Description:
    Turns a declarations file into the text it stands for: comments removed,
    the files it includes read in place, and its macros replaced.

    Reads what the packs use: #include of a file beside the one that names it,
    #define with or without arguments, #undef, #ifdef, #ifndef, #else and
    #endif. #pragma is passed over. Anything else stops with an error rather
    than being read wrongly.

Parameters:
    path    - The file to read [String]
    text    - Receives the preprocessed text [String]
    origins - Receives, for each line of text, the file and line it came from [Array]
    error   - Receives the file's name, line and reason where it cannot be read -
              never its folder: the caller logs it [String]

Returns:
    True when the file was read
---------------------------------------------------------------------------- */
#include "functions/config/config.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <unordered_map>

namespace bmkhs {
namespace {

constexpr int INCLUDE_DEPTH_MAX = 32;
constexpr int MACRO_DEPTH_MAX   = 64;

struct Macro {
    bool takesArguments = false;
    std::vector<std::string> parameters;
    std::string body;
};

struct Preprocessor {
    std::unordered_map<std::string, Macro> macros;
    std::vector<std::string> expanding;     //the macros being replaced, so none is replaced inside itself
    std::string* text = nullptr;
    std::vector<ConfigOrigin>* origins = nullptr;
    std::string error;
};

//An #ifdef or #ifndef that has not reached its #endif
struct Condition {
    bool outerActive = false;
    bool met = false;
    bool inElse = false;
    bool active() const { return outerActive && (met != inElse); }
};

bool isNameStart(char c) { return std::isalpha(static_cast<unsigned char>(c)) || c == '_'; }
bool isNameChar(char c)  { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; }
bool isBlank(char c)     { return c == ' ' || c == '\t'; }

std::string trim(std::string_view s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.remove_prefix(1);
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back())))  s.remove_suffix(1);
    return std::string(s);
}

bool fail(Preprocessor& p, const ConfigOrigin& at, const std::string& what) {
    p.error = at.file + "(" + std::to_string(at.line) + "): " + what;
    return false;
}

//The end of the quoted text that starts at s[start]. A doubled quote is a quote inside it.
size_t quotedEnd(std::string_view s, size_t start) {
    size_t i = start + 1;
    while (i < s.size()) {
        if (s[i] == '"') {
            if (i + 1 < s.size() && s[i + 1] == '"') { i += 2; continue; }
            return i + 1;
        }
        ++i;
    }
    return s.size();
}

//Comments become spaces. Line breaks stay, so every line keeps its number.
void removeComments(std::string& content) {
    size_t i = 0;
    while (i < content.size()) {
        if (content[i] == '"') {
            size_t end = i + 1;
            while (end < content.size() && content[end] != '\n') {
                if (content[end] == '"') {
                    if (end + 1 < content.size() && content[end + 1] == '"') { end += 2; continue; }
                    ++end;
                    break;
                }
                ++end;
            }
            i = end;
        } else if (content.compare(i, 2, "//") == 0) {
            while (i < content.size() && content[i] != '\n') content[i++] = ' ';
        } else if (content.compare(i, 2, "/*") == 0) {
            const size_t close = content.find("*/", i + 2);
            const size_t end = close == std::string::npos ? content.size() : close + 2;
            for (; i < end; ++i) {
                if (content[i] != '\n') content[i] = ' ';
            }
        } else {
            ++i;
        }
    }
}

//A macro's body with its arguments put in for its parameters
std::string substitute(const Macro& macro, const std::vector<std::string>& arguments) {
    std::string out;
    const std::string_view body = macro.body;
    size_t i = 0;
    while (i < body.size()) {
        if (body[i] == '"') {
            const size_t end = quotedEnd(body, i);
            out.append(body.substr(i, end - i));
            i = end;
        } else if (isNameChar(body[i])) {
            size_t end = i;
            while (end < body.size() && isNameChar(body[end])) ++end;
            const std::string_view word = body.substr(i, end - i);
            const auto parameter = std::find(macro.parameters.begin(), macro.parameters.end(), word);
            if (parameter == macro.parameters.end()) out.append(word);
            else out.append(arguments[parameter - macro.parameters.begin()]);
            i = end;
        } else {
            out.push_back(body[i++]);
        }
    }
    return out;
}

bool expand(Preprocessor& p, std::string_view line, const ConfigOrigin& at, std::string& out) {
    size_t i = 0;
    while (i < line.size()) {
        if (line[i] == '"') {
            const size_t end = quotedEnd(line, i);
            out.append(line.substr(i, end - i));
            i = end;
            continue;
        }
        if (!isNameChar(line[i])) {
            out.push_back(line[i++]);
            continue;
        }
        size_t end = i;
        while (end < line.size() && isNameChar(line[end])) ++end;
        const std::string name(line.substr(i, end - i));
        const auto found = isNameStart(name.front()) ? p.macros.find(name) : p.macros.end();
        if (found == p.macros.end() || std::find(p.expanding.begin(), p.expanding.end(), name) != p.expanding.end()) {
            out.append(name);
            i = end;
            continue;
        }

        const Macro& macro = found->second;
        std::string replaced;
        if (!macro.takesArguments) {
            replaced = macro.body;
            i = end;
        } else {
            size_t open = end;
            while (open < line.size() && isBlank(line[open])) ++open;
            if (open >= line.size() || line[open] != '(') {
                out.append(name);
                i = end;
                continue;
            }
            std::vector<std::string> arguments;
            std::string argument;
            int depth = 0;
            bool closed = false;
            size_t k = open + 1;
            while (k < line.size()) {
                const char c = line[k];
                if (c == '"') {
                    const size_t quoted = quotedEnd(line, k);
                    argument.append(line.substr(k, quoted - k));
                    k = quoted;
                    continue;
                }
                if (c == ')' && depth == 0) { closed = true; break; }
                if (c == ',' && depth == 0) {
                    arguments.push_back(argument);
                    argument.clear();
                    ++k;
                    continue;
                }
                if (c == '(') ++depth;
                if (c == ')') --depth;
                argument.push_back(c);
                ++k;
            }
            if (!closed) return fail(p, at, "the arguments of " + name + " are not closed on this line");
            if (!(arguments.empty() && macro.parameters.empty() && trim(argument).empty())) arguments.push_back(argument);
            if (arguments.size() != macro.parameters.size()) {
                return fail(p, at, name + " takes " + std::to_string(macro.parameters.size()) + " arguments, "
                    + std::to_string(arguments.size()) + " given");
            }
            replaced = substitute(macro, arguments);
            i = k + 1;
        }

        if (p.expanding.size() >= MACRO_DEPTH_MAX) return fail(p, at, "macros nest too deeply at " + name);
        p.expanding.push_back(name);
        const bool expanded = expand(p, replaced, at, out);
        p.expanding.pop_back();
        if (!expanded) return false;
    }
    return true;
}

bool define(Preprocessor& p, std::string_view rest, const ConfigOrigin& at) {
    size_t i = 0;
    while (i < rest.size() && isBlank(rest[i])) ++i;
    const size_t start = i;
    while (i < rest.size() && isNameChar(rest[i])) ++i;
    const std::string name(rest.substr(start, i - start));
    if (name.empty() || !isNameStart(name.front())) return fail(p, at, "#define names no macro");

    Macro macro;
    if (i < rest.size() && rest[i] == '(') {
        const size_t close = rest.find(')', i);
        if (close == std::string_view::npos) return fail(p, at, "the parameters of " + name + " are not closed");
        macro.takesArguments = true;
        std::string_view list = rest.substr(i + 1, close - i - 1);
        while (!trim(list).empty()) {
            const size_t comma = list.find(',');
            macro.parameters.push_back(trim(list.substr(0, comma)));
            if (comma == std::string_view::npos) break;
            list.remove_prefix(comma + 1);
        }
        i = close + 1;
    }
    macro.body = trim(rest.substr(i));

    for (size_t k = 0; k < macro.body.size(); ++k) {
        if (macro.body[k] == '"') { k = quotedEnd(macro.body, k) - 1; continue; }
        if (macro.body[k] == '#') return fail(p, at, "the # and ## operators in " + name + " are not read");
    }
    p.macros[name] = std::move(macro);
    return true;
}

bool processFile(Preprocessor& p, const std::filesystem::path& path, int depth, const ConfigOrigin* includedAt) {
    const std::string name = path.filename().string();
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        if (includedAt) return fail(p, *includedAt, "cannot open " + name);
        p.error = "cannot open " + name;
        return false;
    }
    std::string content((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    if (content.compare(0, 3, "\xEF\xBB\xBF") == 0) content.erase(0, 3);
    removeComments(content);

    std::vector<std::string> lines;
    for (size_t start = 0; start <= content.size();) {
        size_t end = content.find('\n', start);
        if (end == std::string::npos) end = content.size();
        std::string line = content.substr(start, end - start);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        lines.push_back(std::move(line));
        start = end + 1;
    }

    std::vector<Condition> conditions;
    for (size_t n = 0; n < lines.size(); ++n) {
        const ConfigOrigin at{name, static_cast<int>(n) + 1};
        const bool active = conditions.empty() || conditions.back().active();
        std::string line = lines[n];

        size_t first = 0;
        while (first < line.size() && isBlank(line[first])) ++first;
        if (first >= line.size() || line[first] != '#') {
            if (!active) continue;
            std::string expanded;
            if (!expand(p, line, at, expanded)) return false;
            p.text->append(expanded);
            p.text->push_back('\n');
            p.origins->push_back(at);
            continue;
        }

        //A directive runs on over each line it ends with a backslash
        line = trim(line);
        while (line.back() == '\\' && n + 1 < lines.size()) {
            line.pop_back();
            line = trim(line + " " + lines[++n]);
        }

        size_t i = 1;
        while (i < line.size() && isBlank(line[i])) ++i;
        const size_t wordStart = i;
        while (i < line.size() && isNameChar(line[i])) ++i;
        const std::string word = line.substr(wordStart, i - wordStart);
        const std::string_view rest = std::string_view(line).substr(i);

        if (word == "ifdef" || word == "ifndef") {
            const bool defined = p.macros.count(trim(rest)) > 0;
            conditions.push_back({active, word == "ifdef" ? defined : !defined, false});
        } else if (word == "else") {
            if (conditions.empty() || conditions.back().inElse) return fail(p, at, "#else without an #ifdef or #ifndef");
            conditions.back().inElse = true;
        } else if (word == "endif") {
            if (conditions.empty()) return fail(p, at, "#endif without an #ifdef or #ifndef");
            conditions.pop_back();
        } else if (!active) {
            continue;
        } else if (word == "include") {
            const std::string named = trim(rest);
            const bool quoted = named.size() >= 2 && named.front() == '"' && named.back() == '"';
            const bool angled = named.size() >= 2 && named.front() == '<' && named.back() == '>';
            if (!quoted && !angled) return fail(p, at, "#include names no file");
            std::string target = named.substr(1, named.size() - 2);
            if (target.empty()) return fail(p, at, "#include names no file");
            if (target.front() == '\\' || target.front() == '/') {
                return fail(p, at, "#include \"" + target + "\" is an Arma path. Only a file beside this one is read");
            }
            if (depth >= INCLUDE_DEPTH_MAX) return fail(p, at, "files include each other too deeply");
            std::replace(target.begin(), target.end(), '\\', '/');
            if (!processFile(p, path.parent_path() / target, depth + 1, &at)) return false;
        } else if (word == "define") {
            if (!define(p, rest, at)) return false;
        } else if (word == "undef") {
            p.macros.erase(trim(rest));
        } else if (word == "pragma") {
            //For the build tools - nothing to read
        } else {
            return fail(p, at, "#" + word + " is not read");
        }
    }

    if (!conditions.empty()) {
        return fail(p, {name, static_cast<int>(lines.size())}, "an #ifdef or #ifndef has no #endif");
    }
    return true;
}

}

bool configPreprocess(const std::string& path, std::string& text, std::vector<ConfigOrigin>& origins, std::string& error) {
    text.clear();
    origins.clear();

    Preprocessor p;
    p.text = &text;
    p.origins = &origins;
    const bool read = processFile(p, std::filesystem::path(path), 0, nullptr);
    error = p.error;
    return read;
}

}
