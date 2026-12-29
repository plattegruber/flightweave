// STUB. Module "sweep". The signatures are final and documented in sweep.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "sweep.h"

namespace flightweave::detail {

ChordClosest chord_closest(Vec3 r0, Vec3 r1) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(r0);
    static_cast<void>(r1);
    return {};
}

LinearApproach linear_approach(Vec3 relative_position,
        Vec3 relative_velocity,
        double t_begin,
        double t_end) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(relative_position);
    static_cast<void>(relative_velocity);
    static_cast<void>(t_begin);
    static_cast<void>(t_end);
    return {};
}

Clearance sweep(const Path& a,
        const Path& b,
        double t_begin,
        double t_end,
        double required_gap,
        double tolerance) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(a);
    static_cast<void>(b);
    static_cast<void>(t_begin);
    static_cast<void>(t_end);
    static_cast<void>(required_gap);
    static_cast<void>(tolerance);
    return {};
}

Clearance sweep_compound(const Path& a,
        std::span<const SphereAt> a_spheres,
        double a_spin,
        const Path& b,
        std::span<const SphereAt> b_spheres,
        double b_spin,
        double t_begin,
        double t_end,
        double required_gap,
        double tolerance,
        double spin_allowance) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(a);
    static_cast<void>(a_spheres);
    static_cast<void>(a_spin);
    static_cast<void>(b);
    static_cast<void>(b_spheres);
    static_cast<void>(b_spin);
    static_cast<void>(t_begin);
    static_cast<void>(t_end);
    static_cast<void>(required_gap);
    static_cast<void>(tolerance);
    static_cast<void>(spin_allowance);
    return {};
}

}  // namespace flightweave::detail
