#include "flightweave_host/scenario.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <utility>

#include "flightweave_host/json.h"

namespace fwhost {

namespace {

bool read_vec3(const json::Value& value, Vec3& out) {
    if (!value.is_array() || value.size() != 3) return false;
    for (std::size_t i = 0; i < 3; ++i) {
        if (!value.at(i).is_number()) return false;
    }
    out = {value.at(0).as_number(), value.at(1).as_number(), value.at(2).as_number()};
    return flightweave::is_finite(out);
}

bool read_id(const json::Value& value, Id& out) {
    if (!value.is_number()) return false;
    const double number = value.as_number();
    if (!(number >= 0.0) || number > 9.0e15 || std::floor(number) != number) return false;
    out = static_cast<Id>(number);
    return true;
}

bool read_positive(const json::Value& value, double& out) {
    if (!value.is_number()) return false;
    out = value.as_number();
    return flightweave::is_finite(out) && out > 0.0;
}

// A whole number in [low, high], checked before anything is converted: a double outside the
// range of the type it is cast to is undefined behaviour, not a wrong value. `high` must be
// exactly representable (at most 2^53).
bool read_whole(const json::Value& value, double low, double high, double& out) {
    if (!value.is_number()) return false;
    out = value.as_number();
    return flightweave::is_finite(out) && out >= low && out <= high && std::floor(out) == out;
}

// Rates in Hz. Far above any physics rate, far inside int.
constexpr double max_rate_hz = 100000.0;
// 2^53: every whole number up to it is a double, so a seed below it is read as written.
constexpr double max_seed = 9007199254740992.0;

double component(Vec3 v, int axis) { return axis == 0 ? v.x : (axis == 1 ? v.y : v.z); }

Vec3 permuted(Vec3 v, const std::array<int, 3>& source) {
    return {component(v, source[0]), component(v, source[1]), component(v, source[2])};
}

Scenario head_on(double half_distance, bool ballistic) {
    Scenario s;
    s.name = ballistic ? "head-on, ballistic second body" : "head-on pair";
    s.seed = 47031;
    s.max_duration = 60.0;
    flightweave::Ability ability;
    ability.max_speed = s.speed_limit;
    ability.max_acceleration = s.acceleration_limit;
    ability.max_braking = s.acceleration_limit;
    AgentSpec a;
    a.id = 1;
    a.radius = 3.3;
    a.ability = ability;
    a.deadline = s.max_duration;
    a.start = {-half_distance, 0, 0};
    a.start_velocity = {8, 0, 0};
    a.finish = {half_distance, 0, 0};
    AgentSpec b = a;
    b.id = 2;
    b.start = {half_distance, 0, 0};
    b.start_velocity = {-8, 0, 0};
    b.finish = {-half_distance, 0, 0};
    b.controlled = !ballistic;
    s.agents = {a, b};
    return s;
}

}  // namespace

LoadResult parse_scenario(std::string_view json_text, std::string name) {
    LoadResult result;
    const json::ParseResult parsed = json::parse(json_text);
    if (!parsed.ok) {
        result.error = "JSON error at line " + std::to_string(parsed.line) + ", column " +
                       std::to_string(parsed.column) + ": " + parsed.error;
        return result;
    }
    const json::Value& root = parsed.value;
    if (!root.is_object()) {
        result.error = "the scenario must be a JSON object";
        return result;
    }
    Scenario s;
    s.name = std::move(name);
    const auto fail = [&result](const std::string& what) {
        result.ok = false;
        result.error = what;
        return result;
    };

    double number = 0;
    if (root.find("seed") != nullptr) {
        if (!read_whole(root["seed"], 0.0, max_seed, number)) {
            return fail("seed must be a whole number from 0 to 9007199254740992 (2^53)");
        }
        s.seed = static_cast<std::uint64_t>(number);
    }
    if (!read_whole(root["physics_hz"], 1.0, max_rate_hz, number)) {
        return fail("physics_hz missing, or not a whole number from 1 to 100000");
    }
    s.physics_hz = static_cast<int>(number);
    if (!read_whole(root["coordination_hz"], 1.0, max_rate_hz, number)) {
        return fail("coordination_hz missing, or not a whole number from 1 to 100000");
    }
    s.coordination_hz = static_cast<int>(number);
    if (s.physics_hz <= 0 || s.coordination_hz <= 0 || s.physics_hz % s.coordination_hz != 0) {
        return fail("physics_hz must be a whole multiple of coordination_hz");
    }
    if (!read_positive(root["max_duration_s"], s.max_duration)) {
        return fail("max_duration_s missing or invalid");
    }

    const json::Value& limits = root["limits"];
    double radius = 0;
    flightweave::Ability ability;
    if (!read_positive(limits["radius_m"], radius)) return fail("limits.radius_m invalid");
    if (!read_positive(limits["min_surface_gap_m"], s.min_surface_gap)) {
        return fail("limits.min_surface_gap_m invalid");
    }
    if (!read_positive(limits["max_speed_mps"], ability.max_speed)) {
        return fail("limits.max_speed_mps invalid");
    }
    if (!read_positive(limits["max_acceleration_mps2"], ability.max_acceleration)) {
        return fail("limits.max_acceleration_mps2 invalid");
    }
    if (!read_positive(limits["max_braking_mps2"], ability.max_braking)) {
        return fail("limits.max_braking_mps2 invalid");
    }
    s.speed_limit = ability.max_speed;
    s.acceleration_limit = std::max(ability.max_acceleration, ability.max_braking);

    if (root.find("group") != nullptr) {
        if (!read_id(root["group"], s.group)) return fail("group invalid");
        s.has_group = true;
    }

    const json::Value& agents = root["agents"];
    if (!agents.is_array() || agents.size() == 0) return fail("agents missing or empty");
    Vec3 sum{};
    for (std::size_t i = 0; i < agents.size(); ++i) {
        const json::Value& entry = agents.at(i);
        AgentSpec agent;
        const std::string where = "agents[" + std::to_string(i) + "]";
        if (!read_id(entry["id"], agent.id)) return fail(where + ".id invalid");
        if (!read_vec3(entry["start_m"], agent.start)) return fail(where + ".start_m invalid");
        if (!read_vec3(entry["finish_m"], agent.finish)) return fail(where + ".finish_m invalid");
        if (entry.find("start_velocity_mps") != nullptr &&
            !read_vec3(entry["start_velocity_mps"], agent.start_velocity)) {
            return fail(where + ".start_velocity_mps invalid");
        }
        if (find_agent(s, agent.id) != s.agents.size()) return fail(where + ".id is a duplicate");
        agent.radius = radius;
        agent.ability = ability;
        agent.deadline = s.max_duration;
        agent.grouped = s.has_group;
        sum = sum + agent.finish;
        s.agents.push_back(agent);
    }
    // Berths are handed to the library as slots about one fixed frame origin. Any point
    // would do; the centroid of the berths keeps the offsets small.
    s.group_origin = sum * (1.0 / static_cast<double>(s.agents.size()));

    const json::Value& obstacles = root["static_obstacles"];
    if (!obstacles.is_null() && !obstacles.is_array()) return fail("static_obstacles invalid");
    for (std::size_t i = 0; i < obstacles.size(); ++i) {
        const json::Value& entry = obstacles.at(i);
        ObstacleSpec obstacle;
        const std::string where = "static_obstacles[" + std::to_string(i) + "]";
        if (!read_id(entry["id"], obstacle.id)) return fail(where + ".id invalid");
        if (!read_vec3(entry["center_m"], obstacle.center)) return fail(where + ".center_m invalid");
        if (!read_positive(entry["radius_m"], obstacle.radius)) {
            return fail(where + ".radius_m invalid");
        }
        s.obstacles.push_back(obstacle);
    }

    if (const json::Value* crossing = root.find("optional_crossing");
        crossing != nullptr && !crossing->is_null()) {
        IntruderSpec intruder;
        if (!read_id((*crossing)["id"], intruder.id)) return fail("optional_crossing.id invalid");
        const json::Value& appears = (*crossing)["appears_s"];
        if (!appears.is_number() || !(appears.as_number() >= 0.0)) {
            return fail("optional_crossing.appears_s invalid");
        }
        intruder.appears = appears.as_number();
        if (!read_vec3((*crossing)["position_at_appearance_m"], intruder.position)) {
            return fail("optional_crossing.position_at_appearance_m invalid");
        }
        if (!read_vec3((*crossing)["velocity_mps"], intruder.velocity)) {
            return fail("optional_crossing.velocity_mps invalid");
        }
        if (!read_positive((*crossing)["radius_m"], intruder.radius)) {
            return fail("optional_crossing.radius_m invalid");
        }
        intruder.cooperative = (*crossing)["cooperative"].as_bool(false);
        s.has_intruder = true;
        s.intruder = intruder;
    }

    if (const json::Value* finish = root.find("finish"); finish != nullptr) {
        if (!read_positive((*finish)["position_tolerance_m"], s.finish.position_tolerance)) {
            return fail("finish.position_tolerance_m invalid");
        }
        if (!read_positive((*finish)["speed_tolerance_mps"], s.finish.speed_tolerance)) {
            return fail("finish.speed_tolerance_mps invalid");
        }
        const json::Value& hold = (*finish)["hold_s"];
        if (!hold.is_number() || !(hold.as_number() >= 0.0)) return fail("finish.hold_s invalid");
        s.finish.hold = hold.as_number();
    }

    result.ok = true;
    result.scenario = std::move(s);
    return result;
}

LoadResult load_scenario(const std::string& path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        LoadResult result;
        result.error = "cannot open " + path;
        return result;
    }
    std::ostringstream buffer;
    buffer << file.rdbuf();
    std::string name = path;
    if (const std::size_t slash = name.find_last_of("/\\"); slash != std::string::npos) {
        name = name.substr(slash + 1);
    }
    return parse_scenario(buffer.str(), name);
}

Scenario with_crossing(Scenario scenario, bool enabled, double shift) {
    scenario.crossing = enabled && scenario.has_intruder;
    scenario.intruder_shift = scenario.crossing ? shift : 0.0;
    return scenario;
}

Scenario with_ability(Scenario scenario, Id agent, double max_acceleration, double max_braking,
                      bool* found) {
    const std::size_t index = find_agent(scenario, agent);
    if (found != nullptr) *found = index != scenario.agents.size();
    if (index != scenario.agents.size()) {
        scenario.agents[index].ability.max_acceleration = max_acceleration;
        scenario.agents[index].ability.max_braking = max_braking;
    }
    return scenario;
}

Scenario with_deadline(Scenario scenario, double seconds) {
    scenario.max_duration = seconds;
    for (AgentSpec& agent : scenario.agents) agent.deadline = seconds;
    return scenario;
}

Scenario a02_weak_member(Scenario school) {
    school = with_ability(std::move(school), 107, 0.5, 0.5);
    school = with_deadline(std::move(school), 150.0);
    school.name += " (A02: 107 at 0.5 m/s^2)";
    return school;
}

Scenario with_origin_shift(Scenario scenario, Vec3 offset) {
    scenario.group_origin = scenario.group_origin + offset;
    for (AgentSpec& agent : scenario.agents) {
        agent.start = agent.start + offset;
        agent.finish = agent.finish + offset;
    }
    for (ObstacleSpec& obstacle : scenario.obstacles) obstacle.center = obstacle.center + offset;
    scenario.intruder.position = scenario.intruder.position + offset;
    return scenario;
}

Scenario with_axes_permuted(Scenario scenario, std::array<int, 3> source) {
    scenario.group_origin = permuted(scenario.group_origin, source);
    for (AgentSpec& agent : scenario.agents) {
        agent.start = permuted(agent.start, source);
        agent.start_velocity = permuted(agent.start_velocity, source);
        agent.finish = permuted(agent.finish, source);
    }
    for (ObstacleSpec& obstacle : scenario.obstacles) {
        obstacle.center = permuted(obstacle.center, source);
    }
    scenario.intruder.position = permuted(scenario.intruder.position, source);
    scenario.intruder.velocity = permuted(scenario.intruder.velocity, source);
    return scenario;
}

Scenario head_on_pair() { return head_on(80.0, false); }

Scenario head_on_ballistic() { return head_on(80.0, true); }

Scenario head_on_vertical(bool ballistic) {
    Scenario s = with_axes_permuted(head_on(80.0, ballistic), {1, 2, 0});
    s.name += ", vertical";
    return s;
}

Scenario head_on_unavoidable() {
    Scenario s = head_on(5.0, false);
    s.name = "head-on pair, unavoidable (+-5 m)";
    s.expect_unavoidable = true;
    s = with_deadline(std::move(s), 10.0);
    return s;
}

IntruderState intruder_at(const Scenario& scenario, double time) {
    IntruderState state;
    if (!scenario.crossing || !scenario.has_intruder) return state;
    const double appears = scenario.intruder.appears + scenario.intruder_shift;
    // A tick that lands on the appearance time to within rounding counts as "appeared".
    if (time < appears - 1e-9) return state;
    state.present = true;
    state.position = scenario.intruder.position + scenario.intruder.velocity * (time - appears);
    state.velocity = scenario.intruder.velocity;
    state.radius = scenario.intruder.radius;
    return state;
}

double run_duration(const Scenario& scenario) {
    double duration = 0;
    for (const AgentSpec& agent : scenario.agents) {
        if (agent.controlled) duration = std::max(duration, agent.deadline);
    }
    return duration > 0 ? duration : scenario.max_duration;
}

std::size_t find_agent(const Scenario& scenario, Id id) {
    for (std::size_t i = 0; i < scenario.agents.size(); ++i) {
        if (scenario.agents[i].id == id) return i;
    }
    return scenario.agents.size();
}

}  // namespace fwhost
