#include "flightweave_host/trace.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <ostream>

namespace fwhost {

namespace {

enum Column : std::size_t {
    c_tick, c_time, c_kind, c_id, c_group, c_phase, c_x, c_y, c_z, c_vx, c_vy, c_vz, c_order,
    c_ref_vx, c_ref_vy, c_ref_vz, c_ax, c_ay, c_az, c_status, c_reason, c_limit_kind,
    c_limit_id, c_closest_gap, c_closest_kind, c_closest_id, c_saturated, c_radius, c_finish_x,
    c_finish_y, c_finish_z, column_count
};

using Row = std::array<std::string, column_count>;

std::string number(double value) {
    if (!std::isfinite(value)) return {};  // an empty cell
    char buffer[40];
    std::snprintf(buffer, sizeof(buffer), "%.6f", value);
    return buffer;
}

void set3(Row& row, std::size_t first, Vec3 v) {
    row[first] = number(v.x);
    row[first + 1] = number(v.y);
    row[first + 2] = number(v.z);
}

void emit(std::ostream& out, const Row& row) {
    for (std::size_t i = 0; i < row.size(); ++i) {
        if (i != 0) out << ',';
        out << row[i];
    }
    out << '\n';
}

const char* entity_name(flightweave::Entity kind) {
    switch (kind) {
        case flightweave::Entity::Agent: return "agent";
        case flightweave::Entity::Group: return "group";
        case flightweave::Entity::Contact: return "contact";
        default: return "";
    }
}

}  // namespace

const char* trace_header() {
    return "tick,time,kind,id,group,phase,x,y,z,vx,vy,vz,order,ref_vx,ref_vy,ref_vz,ax,ay,az,"
           "status,reason,limit_kind,limit_id,closest_gap,closest_kind,closest_id,saturated,"
           "radius,finish_x,finish_y,finish_z";
}

TraceStats write_trace(std::ostream& out, const Scenario& scenario, const Recording& recording,
                       const ClearanceReport& clearance, const TraceOptions& options) {
    TraceStats stats;
    out << trace_header() << '\n';
    const std::size_t n = recording.ids.size();
    const std::uint32_t every = options.every == 0 ? 1 : options.every;
    bool obstacles_written = false;
    for (std::size_t f = 0; f < recording.frames.size(); ++f) {
        const Frame& frame = recording.frames[f];
        const bool is_last = f + 1 == recording.frames.size();
        if (frame.tick % every != 0 && !is_last) continue;
        const std::string tick = std::to_string(frame.tick);
        const std::string time = number(frame.time);

        if (!obstacles_written) {
            obstacles_written = true;
            for (const ObstacleSpec& obstacle : scenario.obstacles) {
                Row row;
                row[c_tick] = tick;
                row[c_time] = time;
                row[c_kind] = "obstacle";
                row[c_id] = std::to_string(obstacle.id);
                set3(row, c_x, obstacle.center);
                set3(row, c_vx, Vec3{});
                row[c_radius] = number(obstacle.radius);
                emit(out, row);
                ++stats.rows;
            }
        }
        if (frame.intruder_present) {
            Row row;
            row[c_tick] = tick;
            row[c_time] = time;
            row[c_kind] = "intruder";
            row[c_id] = std::to_string(scenario.intruder.id);
            set3(row, c_x, frame.intruder_position);
            set3(row, c_vx, scenario.intruder.velocity);
            row[c_radius] = number(scenario.intruder.radius);
            emit(out, row);
            ++stats.rows;
        }

        const CoordinationRecord* coordination = coordination_at(recording, frame.tick);
        for (std::size_t i = 0; i < n && i < frame.agents.size(); ++i) {
            if (options.only_agent != no_id && recording.ids[i] != options.only_agent) continue;
            const AgentSample& sample = frame.agents[i];
            Row row;
            row[c_tick] = tick;
            row[c_time] = time;
            row[c_kind] = "agent";
            row[c_id] = std::to_string(recording.ids[i]);
            set3(row, c_x, sample.position);
            set3(row, c_vx, sample.velocity);
            set3(row, c_ref_vx, sample.reference_velocity);
            set3(row, c_ax, sample.acceleration);
            row[c_saturated] = sample.saturated ? "1" : "0";
            if (i < scenario.agents.size()) {
                const AgentSpec& spec = scenario.agents[i];
                if (spec.grouped && scenario.has_group) row[c_group] = std::to_string(scenario.group);
                row[c_radius] = number(spec.radius);
                if (spec.controlled) set3(row, c_finish_x, spec.finish);
            }
            if (coordination != nullptr && i < coordination->orders.size() &&
                coordination->orders[i].present) {
                const OrderRecord& order = coordination->orders[i];
                row[c_phase] = flightweave::describe(order.phase);
                row[c_order] = flightweave::describe(order.kind);
                row[c_status] = flightweave::describe(order.status);
                row[c_reason] = flightweave::describe(order.reason);
                row[c_limit_kind] = entity_name(order.limiting_kind);
                if (order.limiting_id != no_id) row[c_limit_id] = std::to_string(order.limiting_id);
            }
            if (f < clearance.nearest.size() && i < clearance.nearest[f].size()) {
                const Nearest& nearest = clearance.nearest[f][i];
                row[c_closest_gap] = number(nearest.gap);
                if (nearest.kind != BodyKind::None) row[c_closest_kind] = describe(nearest.kind);
                if (nearest.id != no_id) row[c_closest_id] = std::to_string(nearest.id);
            }
            emit(out, row);
            ++stats.rows;
            ++stats.agent_rows;
        }
    }
    return stats;
}

bool write_trace_file(const std::string& path, const Scenario& scenario,
                      const Recording& recording, const ClearanceReport& clearance,
                      const TraceOptions& options, TraceStats* stats) {
    std::ofstream file(path);
    if (!file) return false;
    const TraceStats written = write_trace(file, scenario, recording, clearance, options);
    if (stats != nullptr) *stats = written;
    file.flush();
    return static_cast<bool>(file);
}

}  // namespace fwhost
