#include "flightweave_host/json.h"

#include <cstdlib>
#include <fstream>
#include <sstream>
#include <utility>

namespace fwhost::json {

namespace {

const Value null_value{};
const std::string empty_string{};

class Parser {
public:
    explicit Parser(std::string_view text) : text_(text) {}

    ParseResult run() {
        ParseResult result;
        skip_whitespace();
        if (!parse_value(result.value, 0)) {
            return fail(std::move(result));
        }
        skip_whitespace();
        if (pos_ != text_.size()) {
            error_ = "unexpected text after the document";
            return fail(std::move(result));
        }
        result.ok = true;
        return result;
    }

private:
    static constexpr int max_depth = 256;

    ParseResult fail(ParseResult result) const {
        result.ok = false;
        result.value = Value{};
        result.error = error_.empty() ? "invalid JSON" : error_;
        result.line = 1;
        result.column = 1;
        for (std::size_t i = 0; i < pos_ && i < text_.size(); ++i) {
            if (text_[i] == '\n') {
                ++result.line;
                result.column = 1;
            } else {
                ++result.column;
            }
        }
        return result;
    }

    bool at_end() const { return pos_ >= text_.size(); }
    char peek() const { return at_end() ? '\0' : text_[pos_]; }

    void skip_whitespace() {
        while (!at_end()) {
            const char c = text_[pos_];
            if (c != ' ' && c != '\t' && c != '\n' && c != '\r') break;
            ++pos_;
        }
    }

    bool literal(std::string_view word) {
        if (text_.substr(pos_, word.size()) != word) {
            error_ = "unknown literal";
            return false;
        }
        pos_ += word.size();
        return true;
    }

    bool parse_value(Value& out, int depth) {
        if (depth > max_depth) {
            error_ = "nested too deeply";
            return false;
        }
        if (at_end()) {
            error_ = "unexpected end of input";
            return false;
        }
        const char c = peek();
        if (c == '{') return parse_object(out, depth);
        if (c == '[') return parse_array(out, depth);
        if (c == '"') {
            std::string text;
            if (!parse_string(text)) return false;
            out = Value::make_string(std::move(text));
            return true;
        }
        if (c == 't') {
            if (!literal("true")) return false;
            out = Value::make_bool(true);
            return true;
        }
        if (c == 'f') {
            if (!literal("false")) return false;
            out = Value::make_bool(false);
            return true;
        }
        if (c == 'n') {
            if (!literal("null")) return false;
            out = Value{};
            return true;
        }
        if (c == '-' || (c >= '0' && c <= '9')) return parse_number(out);
        error_ = "unexpected character";
        return false;
    }

    static bool is_digit(char c) { return c >= '0' && c <= '9'; }

    bool parse_number(Value& out) {
        const std::size_t start = pos_;
        if (peek() == '-') ++pos_;
        if (!is_digit(peek())) {
            error_ = "malformed number";
            return false;
        }
        if (peek() == '0') {
            ++pos_;
        } else {
            while (is_digit(peek())) ++pos_;
        }
        if (peek() == '.') {
            ++pos_;
            if (!is_digit(peek())) {
                error_ = "malformed number";
                return false;
            }
            while (is_digit(peek())) ++pos_;
        }
        if (peek() == 'e' || peek() == 'E') {
            ++pos_;
            if (peek() == '+' || peek() == '-') ++pos_;
            if (!is_digit(peek())) {
                error_ = "malformed number";
                return false;
            }
            while (is_digit(peek())) ++pos_;
        }
        // The grammar is checked above, so strtod sees a plain decimal number.
        const std::string token(text_.substr(start, pos_ - start));
        out = Value::make_number(std::strtod(token.c_str(), nullptr));
        return true;
    }

    bool parse_hex4(unsigned& out) {
        if (pos_ + 4 > text_.size()) {
            error_ = "truncated \\u escape";
            return false;
        }
        out = 0;
        for (int i = 0; i < 4; ++i) {
            const char c = text_[pos_++];
            unsigned digit = 0;
            if (c >= '0' && c <= '9') {
                digit = static_cast<unsigned>(c - '0');
            } else if (c >= 'a' && c <= 'f') {
                digit = static_cast<unsigned>(c - 'a') + 10u;
            } else if (c >= 'A' && c <= 'F') {
                digit = static_cast<unsigned>(c - 'A') + 10u;
            } else {
                error_ = "bad \\u escape";
                return false;
            }
            out = out * 16u + digit;
        }
        return true;
    }

    static void append_utf8(std::string& out, unsigned code) {
        if (code < 0x80u) {
            out.push_back(static_cast<char>(code));
        } else if (code < 0x800u) {
            out.push_back(static_cast<char>(0xC0u | (code >> 6)));
            out.push_back(static_cast<char>(0x80u | (code & 0x3Fu)));
        } else if (code < 0x10000u) {
            out.push_back(static_cast<char>(0xE0u | (code >> 12)));
            out.push_back(static_cast<char>(0x80u | ((code >> 6) & 0x3Fu)));
            out.push_back(static_cast<char>(0x80u | (code & 0x3Fu)));
        } else {
            out.push_back(static_cast<char>(0xF0u | (code >> 18)));
            out.push_back(static_cast<char>(0x80u | ((code >> 12) & 0x3Fu)));
            out.push_back(static_cast<char>(0x80u | ((code >> 6) & 0x3Fu)));
            out.push_back(static_cast<char>(0x80u | (code & 0x3Fu)));
        }
    }

    bool parse_string(std::string& out) {
        ++pos_;  // opening quote
        for (;;) {
            if (at_end()) {
                error_ = "unterminated string";
                return false;
            }
            const char c = text_[pos_++];
            if (c == '"') return true;
            if (static_cast<unsigned char>(c) < 0x20u) {
                error_ = "control character in string";
                return false;
            }
            if (c != '\\') {
                out.push_back(c);
                continue;
            }
            if (at_end()) {
                error_ = "unterminated escape";
                return false;
            }
            const char e = text_[pos_++];
            switch (e) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    unsigned code = 0;
                    if (!parse_hex4(code)) return false;
                    if (code >= 0xD800u && code <= 0xDBFFu) {
                        unsigned low = 0;
                        if (text_.substr(pos_, 2) != "\\u") {
                            error_ = "unpaired surrogate";
                            return false;
                        }
                        pos_ += 2;
                        if (!parse_hex4(low)) return false;
                        if (low < 0xDC00u || low > 0xDFFFu) {
                            error_ = "unpaired surrogate";
                            return false;
                        }
                        code = 0x10000u + ((code - 0xD800u) << 10) + (low - 0xDC00u);
                    } else if (code >= 0xDC00u && code <= 0xDFFFu) {
                        error_ = "unpaired surrogate";
                        return false;
                    }
                    append_utf8(out, code);
                    break;
                }
                default:
                    error_ = "unknown escape";
                    return false;
            }
        }
    }

    bool parse_array(Value& out, int depth) {
        ++pos_;  // [
        std::vector<Value> items;
        skip_whitespace();
        if (peek() == ']') {
            ++pos_;
            out = Value::make_array(std::move(items));
            return true;
        }
        for (;;) {
            skip_whitespace();
            Value item;
            if (!parse_value(item, depth + 1)) return false;
            items.push_back(std::move(item));
            skip_whitespace();
            if (peek() == ',') {
                ++pos_;
                continue;
            }
            if (peek() == ']') {
                ++pos_;
                out = Value::make_array(std::move(items));
                return true;
            }
            error_ = "expected ',' or ']'";
            return false;
        }
    }

    bool parse_object(Value& out, int depth) {
        ++pos_;  // {
        std::vector<std::string> keys;
        std::vector<Value> values;
        skip_whitespace();
        if (peek() == '}') {
            ++pos_;
            out = Value::make_object(std::move(keys), std::move(values));
            return true;
        }
        for (;;) {
            skip_whitespace();
            if (peek() != '"') {
                error_ = "expected a member name";
                return false;
            }
            std::string name;
            if (!parse_string(name)) return false;
            skip_whitespace();
            if (peek() != ':') {
                error_ = "expected ':'";
                return false;
            }
            ++pos_;
            skip_whitespace();
            Value item;
            if (!parse_value(item, depth + 1)) return false;
            keys.push_back(std::move(name));
            values.push_back(std::move(item));
            skip_whitespace();
            if (peek() == ',') {
                ++pos_;
                continue;
            }
            if (peek() == '}') {
                ++pos_;
                out = Value::make_object(std::move(keys), std::move(values));
                return true;
            }
            error_ = "expected ',' or '}'";
            return false;
        }
    }

    std::string_view text_;
    std::size_t pos_ = 0;
    std::string error_;
};

}  // namespace

const Value& Value::at(std::size_t index) const {
    return index < items_.size() ? items_[index] : null_value;
}

const Value* Value::find(std::string_view name) const {
    if (type_ != Type::Object) return nullptr;
    for (std::size_t i = 0; i < keys_.size(); ++i) {
        if (keys_[i] == name) return &items_[i];
    }
    return nullptr;
}

const Value& Value::operator[](std::string_view name) const {
    const Value* found = find(name);
    return found != nullptr ? *found : null_value;
}

const std::string& Value::key(std::size_t index) const {
    return index < keys_.size() ? keys_[index] : empty_string;
}

Value Value::make_bool(bool value) {
    Value v;
    v.type_ = Type::Bool;
    v.bool_ = value;
    return v;
}

Value Value::make_number(double value) {
    Value v;
    v.type_ = Type::Number;
    v.number_ = value;
    return v;
}

Value Value::make_string(std::string value) {
    Value v;
    v.type_ = Type::String;
    v.string_ = std::move(value);
    return v;
}

Value Value::make_array(std::vector<Value> items) {
    Value v;
    v.type_ = Type::Array;
    v.items_ = std::move(items);
    return v;
}

Value Value::make_object(std::vector<std::string> keys, std::vector<Value> values) {
    Value v;
    v.type_ = Type::Object;
    v.keys_ = std::move(keys);
    v.items_ = std::move(values);
    return v;
}

ParseResult parse(std::string_view text) { return Parser(text).run(); }

ParseResult parse_file(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        ParseResult result;
        result.error = "cannot open " + path;
        return result;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    const std::string text = buffer.str();
    return parse(text);
}

}  // namespace fwhost::json
