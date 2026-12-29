// A minimal JSON reader with no dependencies: enough for the fixtures (objects, arrays,
// strings with escapes, numbers, true / false / null). It reads; it does not write.
#pragma once

#include <cstddef>
#include <string>
#include <string_view>
#include <vector>

namespace fwhost::json {

class Value {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };

    Value() = default;

    Type type() const { return type_; }
    bool is_null() const { return type_ == Type::Null; }
    bool is_bool() const { return type_ == Type::Bool; }
    bool is_number() const { return type_ == Type::Number; }
    bool is_string() const { return type_ == Type::String; }
    bool is_array() const { return type_ == Type::Array; }
    bool is_object() const { return type_ == Type::Object; }

    // The value, or `fallback` when this is not of that type.
    bool as_bool(bool fallback = false) const { return is_bool() ? bool_ : fallback; }
    double as_number(double fallback = 0.0) const { return is_number() ? number_ : fallback; }
    // The text of a string; empty for anything else.
    const std::string& as_string() const { return string_; }

    // Elements of an array, or member values of an object in file order; 0 otherwise.
    std::size_t size() const { return items_.size(); }
    // Element of an array or member value of an object by position; a null Value when out
    // of range.
    const Value& at(std::size_t index) const;
    // Member of an object by key (the first if a key is repeated); nullptr when absent.
    const Value* find(std::string_view key) const;
    // The same, with a null Value when absent, so lookups can be chained.
    const Value& operator[](std::string_view key) const;
    const Value& operator[](const char* key) const { return (*this)[std::string_view(key)]; }
    // Key of the member at `index` of an object; empty otherwise.
    const std::string& key(std::size_t index) const;
    const std::vector<Value>& items() const { return items_; }

    static Value make_bool(bool value);
    static Value make_number(double value);
    static Value make_string(std::string value);
    static Value make_array(std::vector<Value> items);
    static Value make_object(std::vector<std::string> keys, std::vector<Value> values);

private:
    Type type_ = Type::Null;
    bool bool_ = false;
    double number_ = 0.0;
    std::string string_;
    std::vector<Value> items_;       // array elements or object member values
    std::vector<std::string> keys_;  // object member keys, parallel to items_
};

struct ParseResult {
    bool ok = false;
    Value value;
    std::string error;       // empty when ok
    std::size_t line = 0;    // 1-based position of the error
    std::size_t column = 0;
};

// Parses one JSON document. Anything but whitespace after it is an error.
ParseResult parse(std::string_view text);
// Reads and parses a file; a file that cannot be read is an error, not an exception.
ParseResult parse_file(const std::string& path);

}  // namespace fwhost::json
