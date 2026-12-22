#pragma once
#include <cstdint>
#include "../sim/Sim_Defs.h"

namespace readtoll {
inline unsigned aging_multiplier() { return 30; }
// ReadToll's 100 C bake equivalence is 30 simulated days per bake hour at 1x.
inline double ns_per_bake_hour()
{
    static const double scale = (30.0 * 24 * 3600 * 1e9) / aging_multiplier();
    return scale;
}

inline double elapsed_bake_hours(sim_time_type elapsed_ns)
{
    return elapsed_ns / ns_per_bake_hour();
}

inline double physical_page_age_hours(sim_time_type now, sim_time_type program_time, double prefill_hours)
{
    return program_time == INVALID_TIME_STAMP ? prefill_hours + elapsed_bake_hours(now)
                                              : elapsed_bake_hours(now - program_time);
}
}
