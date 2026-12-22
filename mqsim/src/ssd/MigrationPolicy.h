#pragma once

#include <cstdint>
#include <functional>
#include <memory>

namespace readtoll {

struct MigrationLocation {
    std::uint64_t ppa = 0;
    unsigned quartile = 0;
    unsigned model_extra_us = 0;
    unsigned next_extra_us = 0;
};

struct MigrationCandidate {
    unsigned stream = 0;
    std::uint64_t lpa = 0, ppa = 0;
    unsigned quartile = 0, model_extra_us = 0;
    std::uint64_t accrued_extra_us = 0;
    bool urgent = false;
};

enum class DispatchResult { Started, Stale, Busy, NoDestination };

struct MigrationStats {
    std::uint64_t rank_weight_evaluations = 0, rank_comparisons = 0;
    std::uint64_t host_page_reads = 0, host_page_writes = 0, windows = 0;
    std::uint64_t window_entries_scanned = 0, peak_window_entries = 0, peak_compact_bytes = 0, wide_windows = 0;
    std::uint64_t hot_page_windows = 0, location_queries = 0;
    std::uint64_t admissions = 0, admitted_urgent = 0, promotions = 0, cancelled_cold = 0;
    std::uint64_t cancelled_write = 0, cancelled_stale = 0, cancelled_risk = 0;
    std::uint64_t idle_resets = 0, cancelled_idle = 0;
    std::uint64_t charged_reads = 0, charged_extra_us = 0;
    std::uint64_t dispatch_probes = 0, busy_probes = 0, no_destination_probes = 0;
    std::uint64_t started_normal = 0, started_urgent = 0;
    std::uint64_t completed_normal = 0, completed_urgent = 0, failed = 0, peak_pending = 0;
};

class MigrationPolicy {
public:
    typedef std::function<bool(unsigned, std::uint64_t, MigrationLocation&)> Resolver;
    typedef std::function<DispatchResult(const MigrationCandidate&)> Dispatch;

    explicit MigrationPolicy(std::uint64_t window_length = 8192, std::uint64_t idle_reset_ns = 3600000000000ULL);
    ~MigrationPolicy();
    bool enabled() const;
    std::uint64_t window_length() const;
    std::uint64_t last_window_duration_ns() const;
    std::uint64_t last_window_work() const; // Distinct entries examined.
    bool is_hot(unsigned stream, std::uint64_t lpa) const;

    // Return true on the actual Kth host page read. Windows use demand order.
    bool host_read(unsigned stream, std::uint64_t lpa, std::uint64_t now_ns);
    void host_write(unsigned stream, std::uint64_t lpa);
    void set_resolver(Resolver resolver);
    // Count once per foreground NAND page read of the current mapping.
    void foreground_read(unsigned stream, std::uint64_t lpa, std::uint64_t ppa,
                         unsigned quartile, unsigned model_extra_us, unsigned applied_extra_us);
    // Resolve relative strength among all 258 layers at this wear and age.
    unsigned quartile(unsigned pe, double capped_age_hours, unsigned layer);
    // FTL checks the live mapping, a legal append frontier, and resource availability.
    // Started transfers the source to the in-flight set until finish().
    bool dispatch(std::uint64_t now_ns, const Dispatch& try_start);
    bool has_dispatchable() const;
    void frontiers_changed();
    void finish(unsigned stream, std::uint64_t lpa, std::uint64_t source_ppa, bool success);
    std::uint64_t pending_count() const;
    std::uint64_t inflight_count() const;
    const MigrationStats& stats() const;
private:
    struct State;
    std::unique_ptr<State> state;
};

MigrationPolicy& migration_policy();

} // namespace readtoll
