#include "flightweave_host/acceptance.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace fwhost {

using flightweave::length;

namespace {

std::string num(double value, int digits = 3) {
    if (std::isnan(value)) return "nan";
    if (std::isinf(value)) return value > 0 ? "inf" : "-inf";
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.*f", digits, value);
    return buffer;
}

std::string json_num(double value) {
    if (!std::isfinite(value)) return "null";
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.9g", value);
    return buffer;
}

std::string json_text(const std::string& text) {
    std::string out = "\"";
    for (const char c : text) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20u) {
                    char buffer[8];
                    std::snprintf(buffer, sizeof(buffer), "\\u%04x", static_cast<unsigned>(c));
                    out += buffer;
                } else {
                    out.push_back(c);
                }
        }
    }
    out.push_back('"');
    return out;
}

std::string id_text(Id id) { return id == no_id ? "-" : std::to_string(id); }

std::string gap_text(const GapRecord& g) {
    if (!std::isfinite(g.gap)) return "none";
    return num(g.gap) + " m (agent " + id_text(g.first) + " vs " + describe(g.other_kind) + " " +
           id_text(g.other) + ", t=" + num(g.time) + " s, tick " + std::to_string(g.tick) + ")";
}

std::string gap_json(const GapRecord& g) {
    std::ostringstream out;
    out << "{\"gap_m\":" << json_num(g.gap) << ",\"agent\":"
        << (g.first == no_id ? std::string("null") : std::to_string(g.first))
        << ",\"other_kind\":" << json_text(describe(g.other_kind)) << ",\"other\":"
        << (g.other == no_id ? std::string("null") : std::to_string(g.other))
        << ",\"tick\":" << g.tick << ",\"time_s\":" << json_num(g.time) << "}";
    return out.str();
}

}  // namespace

Summary evaluate(const Scenario& scenario, const Recording& recording,
                 const ClearanceReport& clearance) {
    Summary s;
    s.scenario = scenario.name;
    s.seed = scenario.seed;
    s.physics_hz = recording.physics_hz;
    s.coordination_hz = recording.coordination_hz;
    s.crossing = scenario.crossing;
    s.intruder_shift = scenario.intruder_shift;
    s.required_gap = scenario.min_surface_gap;
    s.min_gap = clearance.overall;
    s.min_gap_agents = clearance.agent_agent;
    s.min_gap_obstacle = clearance.agent_obstacle;
    s.min_gap_intruder = clearance.agent_intruder;

    const auto fail = [&s](const char* check, const std::string& detail) {
        // One line per check and agent is enough; the trace has the rest.
        if (s.failures.size() < 200) s.failures.push_back({check, detail});
    };

    const std::size_t n = scenario.agents.size();
    s.agents.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        s.agents[i].id = scenario.agents[i].id;
        s.agents[i].controlled = scenario.agents[i].controlled;
        s.agents[i].deadline = scenario.agents[i].deadline;
        if (scenario.agents[i].controlled) ++s.controlled;
    }
    if (recording.frames.empty() || recording.ids.size() != n || recording.physics_hz <= 0) {
        fail("continuity", "the recording is empty or does not match the scenario");
        return s;
    }
    const double hz = static_cast<double>(recording.physics_hz);
    const double h = 1.0 / hz;
    const Frame& last = recording.frames.back();
    s.run_time = last.time;
    s.physics_ticks = last.tick - recording.frames.front().tick;
    s.final_state_hash = last.state_hash;

    // --- continuity of the record itself
    bool frames_ok = true;
    for (std::size_t f = 0; f < recording.frames.size(); ++f) {
        const Frame& frame = recording.frames[f];
        if (frame.agents.size() != n) {
            fail("continuity", "tick " + std::to_string(frame.tick) + " does not hold every agent");
            frames_ok = false;
            break;
        }
        if (f > 0 && frame.tick != recording.frames[f - 1].tick + 1) {
            fail("continuity", "tick " + std::to_string(frame.tick) + " does not follow tick " +
                                   std::to_string(recording.frames[f - 1].tick));
            frames_ok = false;
            break;
        }
    }
    if (!frames_ok) return s;

    // --- per agent: kinematics, limits, arrival
    const double slack = 1e-6;
    const std::int64_t hold_ticks =
        static_cast<std::int64_t>(std::ceil(scenario.finish.hold * hz - 1e-9));
    double last_arrival = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const AgentSpec& spec = scenario.agents[i];
        AgentOutcome& a = s.agents[i];
        const double own_limit =
            std::min(scenario.acceleration_limit,
                     std::max(spec.ability.max_acceleration, spec.ability.max_braking) *
                         std::clamp(spec.ability.authority, 0.0, 1.0));
        std::int64_t inside_since = -1;
        double moving_time = 0;
        bool limit_reported = false;
        bool jump_reported = false;
        for (std::size_t f = 0; f < recording.frames.size(); ++f) {
            const Frame& frame = recording.frames[f];
            const AgentSample& now = frame.agents[i];
            const double speed = length(now.velocity);
            if (!flightweave::is_finite(now.position) || !flightweave::is_finite(now.velocity)) {
                if (!jump_reported) {
                    fail("continuity", "agent " + id_text(a.id) + " has a non-finite state at tick " +
                                           std::to_string(frame.tick));
                    jump_reported = true;
                }
                continue;
            }
            if (speed > a.peak_speed) a.peak_speed = speed;
            if (speed > s.peak_speed) {
                s.peak_speed = speed;
                s.peak_speed_id = a.id;
                s.peak_speed_time = frame.time;
            }
            if (now.saturated) {
                ++a.saturation_ticks;
                ++s.saturation_ticks;
            }
            if (now.tracking_error > a.max_tracking_error) {
                a.max_tracking_error = now.tracking_error;
            }
            if (f > 0) {
                const AgentSample& before = recording.frames[f - 1].agents[i];
                const double acceleration = length(now.velocity - before.velocity) * hz;
                const double moved = length(now.position - before.position);
                a.path_length += moved;
                if (speed >= scenario.finish.speed_tolerance) moving_time += h;
                if (acceleration > a.peak_acceleration) a.peak_acceleration = acceleration;
                if (acceleration > s.peak_acceleration) {
                    s.peak_acceleration = acceleration;
                    s.peak_acceleration_id = a.id;
                    s.peak_acceleration_time = frame.time;
                }
                const double fastest = std::max(speed, length(before.velocity));
                if (!jump_reported && moved > fastest * h * (1.0 + slack) + 1e-9) {
                    fail("continuity",
                         "agent " + id_text(a.id) + " moved " + num(moved, 6) + " m in one step at tick " +
                             std::to_string(frame.tick) + ", more than its speed allows (pose jump)");
                    jump_reported = true;
                }
                if (!limit_reported && spec.controlled &&
                    acceleration > own_limit * (1.0 + slack) + 1e-9) {
                    fail("limits", "agent " + id_text(a.id) + " accelerated at " + num(acceleration, 4) +
                                       " m/s^2 at t=" + num(frame.time) + " s (limit " +
                                       num(own_limit, 4) + ")");
                    limit_reported = true;
                }
            }
            const bool inside =
                length(now.position - spec.finish) <= scenario.finish.position_tolerance &&
                speed < scenario.finish.speed_tolerance;
            if (!inside) {
                inside_since = -1;
            } else if (inside_since < 0) {
                inside_since = static_cast<std::int64_t>(frame.tick);
            }
        }
        if (spec.controlled && a.peak_speed > scenario.speed_limit * (1.0 + slack)) {
            fail("limits", "agent " + id_text(a.id) + " reached " + num(a.peak_speed, 4) +
                               " m/s (limit " + num(scenario.speed_limit, 4) + ")");
        }
        a.mean_moving_speed = moving_time > 0 ? a.path_length / moving_time : 0.0;
        a.final_distance = length(last.agents[i].position - spec.finish);
        a.final_speed = length(last.agents[i].velocity);
        if (i < clearance.per_agent.size()) {
            const GapRecord& g = clearance.per_agent[i];
            a.min_gap = g.gap;
            a.min_gap_time = g.time;
            // per_agent records name this agent first; the other party is what matters here.
            a.min_gap_kind = g.other_kind;
            a.min_gap_other = g.other;
        }
        if (a.max_tracking_error > s.max_tracking_error) {
            s.max_tracking_error = a.max_tracking_error;
            s.max_tracking_error_id = a.id;
        }
        if (!spec.controlled) continue;
        if (inside_since >= 0 &&
            static_cast<std::int64_t>(last.tick) - inside_since >= hold_ticks) {
            a.arrived = true;
            a.arrival_time = static_cast<double>(inside_since + hold_ticks) * h;
        }
        if (scenario.expect_unavoidable) continue;
        if (!a.arrived) {
            fail("arrival", "agent " + id_text(a.id) + " did not finish: " + num(a.final_distance) +
                                " m from its finish at " + num(a.final_speed) + " m/s when the run ended");
        } else if (a.arrival_time > spec.deadline + 1e-9) {
            fail("arrival", "agent " + id_text(a.id) + " finished at " + num(a.arrival_time) +
                                " s, after its deadline of " + num(spec.deadline) + " s");
            a.arrived = false;
        } else {
            ++s.arrived;
            last_arrival = std::max(last_arrival, a.arrival_time);
        }
    }
    if (s.arrived == s.controlled) s.arrival_time = last_arrival;

    // --- clearance
    if (!scenario.expect_unavoidable) {
        const GapRecord* kinds[3] = {&clearance.agent_agent, &clearance.agent_obstacle,
                                     &clearance.agent_intruder};
        for (const GapRecord* g : kinds) {
            if (g->gap < scenario.min_surface_gap) {
                fail("clearance", "swept gap " + gap_text(*g) + " is below the required " +
                                      num(scenario.min_surface_gap) + " m");
            }
        }
        if (clearance.substeps + 1 < recording.frames.size()) {
            fail("clearance", "the clearance report does not cover the whole recording");
        }
    }

    // --- orders
    const double cdt = recording.coordination_hz > 0
                           ? 1.0 / static_cast<double>(recording.coordination_hz)
                           : 0.0;
    std::vector<char> seen_first(n, 0);
    bool missing_reported = false;
    bool finite_reported = false;
    for (const CoordinationRecord& record : recording.coordination) {
        ++s.coordination_ticks;
        if (!record.committed) {
            ++s.rejected_ticks;
            continue;
        }
        if (record.missing_orders > 0 && !missing_reported) {
            fail("orders", "coordination tick " + std::to_string(record.tick) + " gave no order to " +
                               std::to_string(record.missing_orders) + " agent(s)");
            missing_reported = true;
        }
        for (std::size_t i = 0; i < n && i < record.orders.size(); ++i) {
            const OrderRecord& order = record.orders[i];
            if (!order.present || !order.fresh) continue;
            const std::size_t status = static_cast<std::size_t>(order.status);
            if (status < status_count) ++s.status_counts[status];
            if (order.host_assist) ++s.host_assist_ticks;
            if (order.status == flightweave::Status::Blocked) {
                s.blocked_time += cdt;
                s.agents[i].blocked_time += cdt;
            }
            if (order.status == flightweave::Status::Waiting) {
                s.waiting_time += cdt;
                s.agents[i].waiting_time += cdt;
            }
            if (!order.finite && !finite_reported) {
                fail("orders", "agent " + id_text(s.agents[i].id) + " received a non-finite order at tick " +
                                   std::to_string(record.tick));
                finite_reported = true;
            }
            if (seen_first[i] == 0) {
                seen_first[i] = 1;
                if (scenario.expect_unavoidable && scenario.agents[i].controlled) {
                    const double asked = length(order.acceleration);
                    if (order.status != flightweave::Status::UnavoidableConflict) {
                        fail("conflict-report",
                             "agent " + id_text(s.agents[i].id) + ": first decision reported " +
                                 flightweave::describe(order.status) + ", not UnavoidableConflict");
                    }
                    if (!order.finite || order.kind == flightweave::OrderKind::None ||
                        (order.acceleration_cap > 0 && asked > order.acceleration_cap * (1.0 + 1e-9))) {
                        fail("conflict-report", "agent " + id_text(s.agents[i].id) +
                                                    ": first order is not a finite bounded recovery");
                    }
                }
            }
        }
    }
    if (scenario.expect_unavoidable) {
        for (std::size_t i = 0; i < n; ++i) {
            if (scenario.agents[i].controlled && seen_first[i] == 0) {
                fail("conflict-report", "agent " + id_text(s.agents[i].id) + " never received an order");
            }
        }
    }

    // --- notes
    if (s.rejected_ticks > 0) {
        s.notes.push_back(std::to_string(s.rejected_ticks) + " of " +
                          std::to_string(s.coordination_ticks) + " coordination ticks were rejected");
    }
    const std::uint64_t conflicts =
        s.status_counts[static_cast<std::size_t>(flightweave::Status::UnavoidableConflict)];
    if (conflicts > 0 && !scenario.expect_unavoidable) {
        s.notes.push_back(std::to_string(conflicts) +
                          " agent-ticks reported UnavoidableConflict (a defect to investigate)");
    }
    if (scenario.expect_unavoidable) {
        s.notes.push_back("unavoidable case: excluded from the collision-free and arrival checks");
    }
    return s;
}

std::string format_summary(const Summary& s, bool per_agent) {
    std::ostringstream out;
    out << "scenario        " << s.scenario << "\n";
    out << "coordinator     " << s.coordinator << "\n";
    out << "seed            " << s.seed << "    physics " << s.physics_hz << " Hz, coordination "
        << s.coordination_hz << " Hz\n";
    out << "crossing        " << (s.crossing ? "on" : "off");
    if (s.crossing) out << " (shift " << num(s.intruder_shift) << " s)";
    out << "\n";
    out << "run time        " << num(s.run_time) << " s simulated (" << s.physics_ticks
        << " physics ticks, " << s.coordination_ticks << " coordination ticks, " << s.rejected_ticks
        << " rejected), " << num(s.wall_seconds) << " s wall\n";
    out << "min swept gap   " << gap_text(s.min_gap) << "; required " << num(s.required_gap) << " m\n";
    out << "  agent-agent   " << gap_text(s.min_gap_agents) << "\n";
    out << "  obstacle      " << gap_text(s.min_gap_obstacle) << "\n";
    out << "  intruder      " << gap_text(s.min_gap_intruder) << "\n";
    out << "arrived         " << s.arrived << " of " << s.controlled;
    if (s.controlled > 0 && s.arrived == s.controlled) {
        out << ", last at " << num(s.arrival_time) << " s";
    }
    out << "\n";
    out << "peak speed      " << num(s.peak_speed, 4) << " m/s (agent " << id_text(s.peak_speed_id)
        << ", t=" << num(s.peak_speed_time) << " s)\n";
    out << "peak accel      " << num(s.peak_acceleration, 4) << " m/s^2 (agent "
        << id_text(s.peak_acceleration_id) << ", t=" << num(s.peak_acceleration_time) << " s)\n";
    out << "saturation      " << s.saturation_ticks << " agent physics ticks\n";
    out << "blocked time    " << num(s.blocked_time) << " agent-s; waiting " << num(s.waiting_time)
        << " agent-s; host assist asked on " << s.host_assist_ticks << " agent-ticks\n";
    out << "tracking error  " << num(s.max_tracking_error, 4) << " m at most (agent "
        << id_text(s.max_tracking_error_id) << ")\n";
    out << "slot changes    " << s.slot_changes << "\n";
    if (s.replay.checked) {
        out << "replay          saved at " << num(s.replay.saved_at) << " s and restored, "
            << s.replay.ticks_compared << " ticks compared: ";
        if (s.replay.diverged) {
            out << "FIRST DIVERGENT TICK " << s.replay.first_divergent_tick;
            if (s.replay.first_divergent_agent != no_id) {
                out << " (command of agent " << s.replay.first_divergent_agent << ")";
            }
            out << "\n";
        } else {
            out << "identical, no divergent tick\n";
        }
    }
    out << "status counts  ";
    for (std::size_t i = 0; i < status_count; ++i) {
        if (s.status_counts[i] == 0) continue;
        out << " " << flightweave::describe(static_cast<flightweave::Status>(i)) << "="
            << s.status_counts[i];
    }
    out << "\n";
    char hash[32];
    std::snprintf(hash, sizeof(hash), "%016llx", static_cast<unsigned long long>(s.final_state_hash));
    out << "state hash      " << hash << "\n";
    if (per_agent) {
        out << "  id      arrived  t_arrive  peak_v  mean_v  peak_a  path_m   min_gap  nearest\n";
        for (const AgentOutcome& a : s.agents) {
            char line[200];
            std::snprintf(line, sizeof(line), "  %-7s %-8s %8s  %6s  %6s  %6s  %7s  %7s  %s %s\n",
                          id_text(a.id).c_str(),
                          a.controlled ? (a.arrived ? "yes" : "NO") : "n/a",
                          a.arrived ? num(a.arrival_time, 2).c_str() : "-",
                          num(a.peak_speed, 2).c_str(), num(a.mean_moving_speed, 2).c_str(),
                          num(a.peak_acceleration, 3).c_str(), num(a.path_length, 1).c_str(),
                          num(a.min_gap, 2).c_str(), describe(a.min_gap_kind),
                          id_text(a.min_gap_other).c_str());
            out << line;
        }
    }
    for (const std::string& note : s.notes) out << "note            " << note << "\n";
    for (const Failure& failure : s.failures) {
        out << "FAILED          [" << failure.check << "] " << failure.detail << "\n";
    }
    out << "result          " << (s.passed() ? "PASS" : "FAIL") << "\n";
    return out.str();
}

std::string summary_json(const Summary& s) {
    std::ostringstream out;
    char hash[32];
    std::snprintf(hash, sizeof(hash), "%016llx", static_cast<unsigned long long>(s.final_state_hash));
    out << "{\n";
    out << "  \"scenario\": " << json_text(s.scenario) << ",\n";
    out << "  \"coordinator\": " << json_text(s.coordinator) << ",\n";
    out << "  \"passed\": " << (s.passed() ? "true" : "false") << ",\n";
    out << "  \"seed\": " << s.seed << ",\n";
    out << "  \"physics_hz\": " << s.physics_hz << ",\n";
    out << "  \"coordination_hz\": " << s.coordination_hz << ",\n";
    out << "  \"crossing\": " << (s.crossing ? "true" : "false") << ",\n";
    out << "  \"intruder_shift_s\": " << json_num(s.intruder_shift) << ",\n";
    out << "  \"run_time_s\": " << json_num(s.run_time) << ",\n";
    out << "  \"wall_seconds\": " << json_num(s.wall_seconds) << ",\n";
    out << "  \"physics_ticks\": " << s.physics_ticks << ",\n";
    out << "  \"coordination_ticks\": " << s.coordination_ticks << ",\n";
    out << "  \"rejected_ticks\": " << s.rejected_ticks << ",\n";
    out << "  \"final_state_hash\": \"" << hash << "\",\n";
    out << "  \"required_gap_m\": " << json_num(s.required_gap) << ",\n";
    out << "  \"min_swept_gap\": " << gap_json(s.min_gap) << ",\n";
    out << "  \"min_swept_gap_agents\": " << gap_json(s.min_gap_agents) << ",\n";
    out << "  \"min_swept_gap_obstacle\": " << gap_json(s.min_gap_obstacle) << ",\n";
    out << "  \"min_swept_gap_intruder\": " << gap_json(s.min_gap_intruder) << ",\n";
    out << "  \"controlled\": " << s.controlled << ",\n";
    out << "  \"arrived\": " << s.arrived << ",\n";
    out << "  \"arrival_time_s\": "
        << (s.controlled > 0 && s.arrived == s.controlled ? json_num(s.arrival_time) : "null") << ",\n";
    out << "  \"saturation_ticks\": " << s.saturation_ticks << ",\n";
    out << "  \"blocked_time_s\": " << json_num(s.blocked_time) << ",\n";
    out << "  \"waiting_time_s\": " << json_num(s.waiting_time) << ",\n";
    out << "  \"host_assist_ticks\": " << s.host_assist_ticks << ",\n";
    out << "  \"peak_acceleration\": {\"mps2\": " << json_num(s.peak_acceleration) << ", \"agent\": "
        << (s.peak_acceleration_id == no_id ? std::string("null")
                                            : std::to_string(s.peak_acceleration_id))
        << ", \"time_s\": " << json_num(s.peak_acceleration_time) << "},\n";
    out << "  \"peak_speed\": {\"mps\": " << json_num(s.peak_speed) << ", \"agent\": "
        << (s.peak_speed_id == no_id ? std::string("null") : std::to_string(s.peak_speed_id))
        << ", \"time_s\": " << json_num(s.peak_speed_time) << "},\n";
    out << "  \"max_tracking_error_m\": " << json_num(s.max_tracking_error) << ",\n";
    out << "  \"slot_changes\": " << s.slot_changes << ",\n";
    if (s.replay.checked) {
        out << "  \"replay\": {\"saved_at_s\": " << s.replay.saved_at << ", \"ticks_compared\": "
            << s.replay.ticks_compared << ", \"diverged\": " << (s.replay.diverged ? "true" : "false")
            << ", \"first_divergent_tick\": ";
        if (s.replay.diverged) {
            out << s.replay.first_divergent_tick;
        } else {
            out << "null";
        }
        out << "},\n";
    }
    out << "  \"status_counts\": {";
    for (std::size_t i = 0; i < status_count; ++i) {
        out << (i == 0 ? "" : ", ")
            << json_text(flightweave::describe(static_cast<flightweave::Status>(i))) << ": "
            << s.status_counts[i];
    }
    out << "},\n";
    out << "  \"agents\": [\n";
    for (std::size_t i = 0; i < s.agents.size(); ++i) {
        const AgentOutcome& a = s.agents[i];
        out << "    {\"id\": " << a.id << ", \"controlled\": " << (a.controlled ? "true" : "false")
            << ", \"arrived\": " << (a.arrived ? "true" : "false") << ", \"arrival_time_s\": "
            << (a.arrived ? json_num(a.arrival_time) : "null") << ", \"deadline_s\": "
            << json_num(a.deadline) << ", \"final_distance_m\": " << json_num(a.final_distance)
            << ", \"final_speed_mps\": " << json_num(a.final_speed) << ", \"peak_speed_mps\": "
            << json_num(a.peak_speed) << ", \"mean_moving_speed_mps\": "
            << json_num(a.mean_moving_speed) << ", \"peak_acceleration_mps2\": "
            << json_num(a.peak_acceleration) << ", \"path_length_m\": " << json_num(a.path_length)
            << ", \"min_gap_m\": " << json_num(a.min_gap) << ", \"min_gap_kind\": "
            << json_text(describe(a.min_gap_kind)) << ", \"min_gap_other\": "
            << (a.min_gap_other == no_id ? std::string("null") : std::to_string(a.min_gap_other))
            << ", \"min_gap_time_s\": " << json_num(a.min_gap_time)
            << ", \"max_tracking_error_m\": " << json_num(a.max_tracking_error)
            << ", \"saturation_ticks\": " << a.saturation_ticks << ", \"blocked_time_s\": "
            << json_num(a.blocked_time) << ", \"waiting_time_s\": " << json_num(a.waiting_time) << "}"
            << (i + 1 < s.agents.size() ? "," : "") << "\n";
    }
    out << "  ],\n";
    out << "  \"notes\": [";
    for (std::size_t i = 0; i < s.notes.size(); ++i) {
        out << (i == 0 ? "" : ", ") << json_text(s.notes[i]);
    }
    out << "],\n";
    out << "  \"failures\": [";
    for (std::size_t i = 0; i < s.failures.size(); ++i) {
        out << (i == 0 ? "" : ", ") << "{\"check\": " << json_text(s.failures[i].check)
            << ", \"detail\": " << json_text(s.failures[i].detail) << "}";
    }
    out << "]\n";
    out << "}\n";
    return out.str();
}

}  // namespace fwhost
