#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include "SSD_Defs.h"

class SSD_Device;
namespace readtoll {
struct PrefillLayout {
    bool enabled = false;
    bool randomized = false;
    uint64_t seed = 0;
};
const PrefillLayout& prefill_layout();

inline bool replay_address_prefill_enabled()
{
    const char* value = std::getenv("READTOLL_PREFILL_REPLAY_ADDRESSING");
    return value && std::strcmp(value, "1") == 0;
}
inline bool initial_mapping_audit_enabled()
{
    const char* value = std::getenv("READTOLL_INITIAL_MAPPING_AUDIT");
    return value && std::strcmp(value, "1") == 0;
}
inline bool initial_readonly_enabled()
{
    const char* value = std::getenv("READTOLL_INITIAL_READONLY");
    return value && std::strcmp(value, "1") == 0;
}
void audit_initialized_mapping(SSD_Device& device, const std::string& trace,
                              LHA_type stream_start, LHA_type stream_end, stream_id_type stream_id);
void require_verified_initial_mapping();
}
