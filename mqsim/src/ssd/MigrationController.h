#pragma once
#include <cstdint>
#include <functional>

namespace readtoll {
// Single serialized controller work queue for this single-device experiment.
// Host bookkeeping runs at arrival. Candidate selection uses simulator events.
struct MigrationWindowWork {
    std::uint64_t page_refs = 0, windows = 0, scan_entries = 0;
};
void submit_migration_metadata(std::function<MigrationWindowWork()> track,
                               std::function<void()> release);
void request_migration_dispatch();
void set_migration_admission(bool open);
void count_migration_frontier();
void queue_migration_observation(std::function<void()> update);
void after_migration_selection(std::function<void()> submit);
void count_migration_step(bool urgent, bool host_waiting);
void report_migration_phase(unsigned phase);
}
