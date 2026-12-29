#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace environments::yaml {

// Scene files use indentation, lists, inline [] and {} collections, and
// plain or quoted scalars. Preserve declaration order when reading rooms.
struct Value {
    enum Kind { scalar, list, mapping } kind;
    unsigned line;
    std::string text{}, key{};
    std::vector<Value> children{};
};

// A view into the document, valid until the scene or asset has been decoded.
struct Node {
    const std::string& path;
    const Value* value;

    explicit operator bool() const { return value != nullptr; }
    bool scalar() const { return value->kind == Value::scalar; }

    [[noreturn]] void fail(const std::string& message) const {
        throw std::runtime_error(path + ":" + std::to_string(value->line) + ": " + message);
    }

    const std::string& text() const {
        if (!scalar()) fail("expected a scalar");
        return value->text;
    }

    double number() const {
        const auto& s = text();
        char* end;
        const double n = std::strtod(s.c_str(),&end);
        if (s.empty() || end != s.data()+s.size() || !std::isfinite(n))
            fail("expected a finite number, got '" + s + "'");
        return n;
    }

    double positive() const {
        const auto n = number();
        if (n <= 0) fail("expected a positive dimension");
        return n;
    }

    template<class T>
    T choice(std::initializer_list<std::pair<const char*,T>> options) const {
        const auto& s = text();
        for (const auto& [key,item] : options) if (s == key) return item;
        fail("unknown value '" + s + "'");
    }

    std::vector<Node> items(int count = -1) const {
        if (value->kind != Value::list) fail("expected a list");
        if (count >= 0 && value->children.size() != std::size_t(count))
            fail("expected " + std::to_string(count) + " entries");
        std::vector<Node> result;
        for (const auto& child : value->children) result.push_back({path,&child});
        return result;
    }

    std::vector<std::pair<std::string,Node>> fields(std::initializer_list<const char*> allowed = {}) const {
        if (value->kind != Value::mapping) fail("expected a mapping");
        std::vector<std::pair<std::string,Node>> result;
        for (const auto& child : value->children) {
            Node node{path,&child};
            if (allowed.size() && std::find(allowed.begin(),allowed.end(),child.key) == allowed.end())
                node.fail("unknown key '" + child.key + "'");
            result.emplace_back(child.key,node);
        }
        return result;
    }

    Node find(const char* name) const {
        if (value->kind != Value::mapping) fail("expected a mapping");
        for (const auto& child : value->children)
            if (child.key == name) return {path,&child};
        return {path,nullptr};
    }

    Node operator[](const char* name) const {
        const auto field = find(name);
        if (!field) fail(std::string("missing '") + name + "'");
        return field;
    }
};

class Document {
    const std::string path;
    std::ifstream input;
    std::string line;
    std::string_view rest;
    unsigned number = 0;
    Value data{Value::mapping,0};

    [[noreturn]] void fail(const std::string& message) const {
        throw std::runtime_error(path + ":" + std::to_string(number) + ": " + message);
    }

    void space() {
        while (!rest.empty() && (rest.front() == ' ' || rest.front() == '\t')) rest.remove_prefix(1);
        if (!rest.empty() && rest.front() == '#') rest = {};
    }

    void next() {
        rest = {};
        while (std::getline(input,line)) {
            ++number;
            if (number == 1 && line.compare(0,3,"\xef\xbb\xbf") == 0) line.erase(0,3);
            if (!line.empty() && line.back() == '\r') line.pop_back();
            const auto start = line.find_first_not_of(' ');
            if (start == line.npos || line[start] == '#') continue;
            if (line[start] == '\t') fail("indent with spaces");
            rest = std::string_view(line).substr(start);
            return;
        }
        if (input.bad()) fail("could not read file");
    }

    std::size_t indent() const { return line.size()-rest.size(); }

    bool dash() const {
        return !rest.empty() && rest.front() == '-' &&
               (rest.size() == 1 || rest[1] == ' ' || rest[1] == '\t');
    }

    bool take(char c) {
        if (rest.empty() || rest.front() != c) return false;
        rest.remove_prefix(1);
        space();
        return true;
    }

    void expect(char c) {
        if (!take(c)) fail(std::string("expected '") + c + "'");
    }

    std::string word() {
        if (rest.empty()) fail("expected a value");
        const char quote = rest.front();
        if (quote == '"' || quote == '\'') {
            rest.remove_prefix(1);
            std::string result;
            while (!rest.empty()) {
                char c = rest.front();
                rest.remove_prefix(1);
                if (c == quote) {
                    if (quote != '\'' || rest.empty() || rest.front() != quote) {
                        space();
                        return result;
                    }
                    rest.remove_prefix(1); // Doubled single quote.
                } else if (quote == '"' && c == '\\') {
                    if (rest.empty()) fail("unfinished escape");
                    c = rest.front();
                    rest.remove_prefix(1);
                    if (c == 'n') c = '\n';
                    else if (c == 'r') c = '\r';
                    else if (c == 't') c = '\t';
                    else if (c != '"' && c != '\\' && c != '/') fail("unsupported escape");
                }
                result += c;
            }
            fail("unterminated quoted value");
        }
        if (std::string_view("&*!|>%@`").find(quote) != rest.npos) fail("unsupported YAML syntax");
        auto end = rest.find_first_of("[]{}:,");
        // A hash embedded in a plain string (e.g. an asset path) is literal.
        end = std::min({end,rest.find(" #"),rest.find("\t#")});
        auto token = rest.substr(0,end);
        if (token.empty()) fail("expected a value");
        rest.remove_prefix(token.size());
        while (!token.empty() && (token.back() == ' ' || token.back() == '\t')) token.remove_suffix(1);
        space();
        return std::string(token);
    }

    void checkKey(const Value& parent, const std::string& name) {
        expect(':');
        for (const auto& child : parent.children)
            if (child.key == name) fail("duplicate key '" + name + "'");
    }

    Value flow(unsigned depth) {
        if (depth > 64) fail("collections nested too deeply");
        const bool list = take('[');
        if (!list && !take('{')) return {Value::scalar,number,word()};
        const char end = list ? ']' : '}';
        Value value{list ? Value::list : Value::mapping,number};
        while (true) {
            if (rest.empty()) next();
            if (take(end)) break;
            std::string name;
            if (!list) {
                name = word();
                checkKey(value,name);
                if (rest.empty()) next();
            }
            value.children.push_back(flow(depth+1));
            value.children.back().key = std::move(name);
            if (rest.empty()) next();
            if (take(end)) break;
            expect(',');
        }
        return value;
    }

    Value inlineValue(unsigned depth) {
        auto value = flow(depth);
        if (!rest.empty()) fail("unexpected text after value");
        next();
        return value;
    }

    Value block(unsigned depth) {
        if (depth > 64) fail("collections nested too deeply");
        if (rest.front() == '[' || rest.front() == '{') return inlineValue(depth);
        const auto level = indent();
        const bool list = dash();
        Value value{list ? Value::list : Value::mapping,number};
        while (!rest.empty() && indent() == level && dash() == list) {
            if (rest == "---") fail("expected one YAML document");
            if (!level && rest == "...") break;
            // A list item can start a mapping on the same line as the dash.
            // Its first key sets the indentation of the following fields.
            std::string name;
            if (list) take('-');
            else {
                name = word();
                if (rest.empty() && value.children.empty()) {
                    next();
                    return {Value::scalar,value.line,std::move(name)};
                }
                checkKey(value,name);
            }
            const bool nested = rest.empty();
            if (nested) {
                next();
                if (rest.empty() || indent() < level || (indent() == level && (list || !dash())))
                    fail("expected an indented value");
            }
            value.children.push_back(list || nested ? block(depth+1) : inlineValue(depth+1));
            value.children.back().key = std::move(name);
            if (!rest.empty() && indent() > level) fail("unexpected indentation");
        }
        return value;
    }

public:
    explicit Document(const std::filesystem::path& file) : path(file.lexically_normal().string()), input(path) {
        if (!input) throw std::runtime_error("cannot open " + path);
        next();
        if (rest == "---") next();
        if (rest.empty() || rest == "...") fail("empty YAML document");
        data = block(0);
        if (rest == "...") next();
        if (!rest.empty()) fail("unexpected content after document");
    }

    Node root() const { return {path,&data}; }
};

} // namespace environments::yaml
