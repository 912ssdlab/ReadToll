#pragma once

#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace readtoll {
inline bool readonly_phased_enabled()
{
    static const bool enabled = [] {
        const char* value = std::getenv("READTOLL_READONLY_PHASED");
        return value && std::strcmp(value, "1") == 0;
    }();
    return enabled;
}

inline bool first_round_writes_enabled()
{
    static const bool enabled = [] {
        const char* value = std::getenv("READTOLL_FIRST_ROUND_WRITES");
        return value && std::strcmp(value, "1") == 0;
    }();
    return enabled;
}

bool readonly_measurement();
void count_foreground_program_origin(unsigned origin, double bake_hours, std::uint64_t applied_ns);
inline bool ldpc_histogram_enabled()
{
    static const bool enabled = [] {
        const char* value = std::getenv("READTOLL_LDPC_HISTOGRAM");
        return value && std::strcmp(value, "1") == 0;
    }();
    return enabled;
}
void count_ssd_write_service(std::uint64_t elapsed_ns);
void count_ssd_read_service(std::uint64_t elapsed_ns, unsigned max_ldpc_level);
void check_read_mapping_allocation(unsigned stream_id, std::uint64_t lpa);
void begin_readonly_phase(unsigned phase, unsigned rounds);
void report_readonly_phase(unsigned phase, unsigned rounds);
void count_internal_ldpc_level(unsigned level);
void count_readonly_foreground(unsigned layer, unsigned level,
                               std::uint64_t nominal_ns, std::uint64_t applied_ns);
}
