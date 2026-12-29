// The reference host's JSON reader.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <string>

#include "flightweave_host/json.h"

using fwhost::json::parse;
using fwhost::json::parse_file;
using fwhost::json::Value;

TEST_CASE("host json: scalars and literals", "[host][json]") {
    CHECK(parse("null").value.is_null());
    CHECK(parse("true").value.as_bool() == true);
    CHECK(parse(" false ").value.as_bool(true) == false);
    CHECK(parse("0").value.as_number() == 0.0);
    CHECK(parse("-0.0").value.as_number() == 0.0);
    CHECK(parse("42").value.as_number() == 42.0);
    CHECK(parse("-1.5e3").value.as_number() == -1500.0);
    CHECK(parse("2E-2").value.as_number() == Catch::Approx(0.02));
    CHECK(parse("-1.3935483870967742").value.as_number() == -1.3935483870967742);
    CHECK(parse("\"abc\"").value.as_string() == "abc");
    // Wrong-type access falls back instead of failing.
    CHECK(parse("\"abc\"").value.as_number(7.0) == 7.0);
    CHECK(parse("3").value.as_string().empty());
}

TEST_CASE("host json: strings with escapes", "[host][json]") {
    const auto r = parse(R"("a\"b\\c\/d\n\t\u0041\u00e9\u20ac\ud83d\ude00")");
    REQUIRE(r.ok);
    CHECK(r.value.as_string() == "a\"b\\c/d\n\tA\xC3\xA9\xE2\x82\xAC\xF0\x9F\x98\x80");
}

TEST_CASE("host json: arrays and objects keep file order", "[host][json]") {
    const auto r = parse(R"({"b": [1, 2, [3, {"x": null}]], "a": {"k": "v"}, "n": -7})");
    REQUIRE(r.ok);
    const Value& root = r.value;
    REQUIRE(root.is_object());
    REQUIRE(root.size() == 3);
    CHECK(root.key(0) == "b");
    CHECK(root.key(1) == "a");
    CHECK(root.key(2) == "n");
    CHECK(root["b"].is_array());
    CHECK(root["b"].size() == 3);
    CHECK(root["b"].at(1).as_number() == 2.0);
    CHECK(root["b"].at(2).at(1)["x"].is_null());
    CHECK(root["b"].at(2).at(1).find("x") != nullptr);
    CHECK(root["a"]["k"].as_string() == "v");
    CHECK(root["n"].as_number() == -7.0);
    // Missing members and out-of-range elements chain to null instead of crashing.
    CHECK(root.find("missing") == nullptr);
    CHECK(root["missing"]["deeper"].at(4).is_null());
    CHECK(root["b"].at(99).is_null());
    CHECK(parse("[]").value.size() == 0);
    CHECK(parse("{}").value.is_object());
}

TEST_CASE("host json: malformed input is an error with a position", "[host][json]") {
    for (const char* bad : {"", "{", "[1,]", "{\"a\":}", "{\"a\" 1}", "[1 2]", "01", "1.", "-",
                            "tru", "\"unterminated", "\"bad \\x escape\"", "\"\\ud800\"", "1 2",
                            "{\"a\":1,}", "nan", "'single'", "[1e]"}) {
        INFO("input: " << bad);
        const auto r = parse(bad);
        CHECK_FALSE(r.ok);
        CHECK_FALSE(r.error.empty());
        CHECK(r.line >= 1);
        CHECK(r.value.is_null());
    }
    const auto r = parse("{\n  \"a\": 1,\n  \"b\": ?\n}");
    REQUIRE_FALSE(r.ok);
    CHECK(r.line == 3);
    CHECK(r.column == 8);
}

TEST_CASE("host json: deep nesting is refused, not overflowed", "[host][json]") {
    const std::string deep(5000, '[');
    CHECK_FALSE(parse(deep).ok);
    std::string fine;
    for (int i = 0; i < 100; ++i) fine += '[';
    for (int i = 0; i < 100; ++i) fine += ']';
    CHECK(parse(fine).ok);
}

TEST_CASE("host json: reads fixtures/hardware.json", "[host][json]") {
    const auto r = parse_file(std::string(FLIGHTWEAVE_FIXTURE_DIR) + "/hardware.json");
    REQUIRE(r.ok);
    const Value& root = r.value;
    CHECK(root["version"].as_number() == 1.0);
    CHECK(root["drone"]["mass_kg"].as_number() == 4500.0);
    CHECK(root["drone"]["com_m"].at(2).as_number() == 0.12);
    REQUIRE(root["drone"]["outlets"].is_array());
    CHECK(root["drone"]["outlets"].size() == 17);
    CHECK(root["drone"]["outlets"].at(0)["id"].as_string() == "Trim_01");
    CHECK(root["drone"]["outlets"].at(1)["force_axis"].at(1).as_number() == -1.0);
    CHECK(root["drone"]["outlets"].at(16)["role"].as_string() == "main");
    CHECK(root["drone"]["outlets"].at(16)["max_N"].as_number() == 120000.0);
    CHECK(root["cassette"]["installed_units"].size() == 4);
    CHECK(root["cassette"]["installed_units"].at(3)["root_m"].at(1).as_number() == -5.55);
    CHECK(root["expected"]["mass_kg"].as_number() == 93000.0);
    CHECK(root["expected"]["com_m"].at(2).as_number() == -1.3935483870967742);
    CHECK(root["expected"]["inertia_diagonal_kg_m2"].at(0).as_number() == 5743206.387032);
}

TEST_CASE("host json: a missing file is an error", "[host][json]") {
    const auto r = parse_file(std::string(FLIGHTWEAVE_FIXTURE_DIR) + "/no_such_file.json");
    CHECK_FALSE(r.ok);
    CHECK_FALSE(r.error.empty());
}
