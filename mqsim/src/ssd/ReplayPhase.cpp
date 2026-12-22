#include "ReplayPhase.h"
#include "MigrationController.h"
#include "InitialMappingAudit.h"
#include "GC_and_WL_Unit_Base.h"
#include "Stats.h"
#include "Retention.h"
#include "../exec/Device_Parameter_Set.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <functional>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace readtoll {
namespace {
using SSD_Components::Stats;

struct DeviceTotals {
    std::uint64_t fg_nominal, fg_applied, internal_nominal, internal_applied;
    std::uint64_t gc_runs, gc_pages, refresh_runs, refresh_pages;
    std::uint64_t wl_runs, wl_pages, clearing_reads;
};

DeviceTotals device_totals()
{
    return {Stats::READTOLL_fg_nominal_ldpc_ns, Stats::READTOLL_fg_applied_ldpc_ns,
            Stats::READTOLL_internal_nominal_ldpc_ns, Stats::READTOLL_internal_applied_ldpc_ns,
            Stats::Total_gc_executions, Stats::Total_page_movements_for_gc,
            Stats::Total_read_refresh_executions, Stats::Total_page_movements_for_read_refresh,
            Stats::Total_wl_executions, Stats::Total_page_movements_for_wl, Stats::Internal_clearing_reads};
}

struct ForegroundCounts {
    std::uint64_t reads, weak_reads, weak_escalated, weak_nominal, weak_applied;
};
unsigned current_phase = 0;
unsigned completed_phases = 0;
bool phase_open = false;
DeviceTotals start{};
SSD_Components::ReadTollPassiveTotals maintenance_start{};
std::pair<unsigned, unsigned> free_blocks_start{};
ForegroundCounts foreground{};
std::array<bool, LayerCount> weak_layers{};
struct OriginReads {
    std::uint64_t reads = 0, applied_ns = 0;
};
std::array<OriginReads, 5> origins{};
std::uint64_t fg_age_sum_millibake_h = 0;
std::vector<std::uint64_t> ssd_read_samples, ssd_write_samples;
std::size_t ssd_phase_begin = 0;
// The LDPC histograms use levels 1 through 7.
std::array<std::uint64_t, 8> request_levels{}, page_levels{}, internal_levels{};

void emit_levels(const char* scope, const std::array<std::uint64_t, 8>& levels)
{
    if (levels[0] && !(first_round_writes_enabled() && !std::strcmp(scope, "request")))
        throw std::logic_error("Measured NAND read missing its LDPC level");
    std::cout << "READTOLL_LDPC_HIST," << scope;
    for (unsigned level = 1; level < levels.size(); ++level) std::cout << ',' << levels[level];
    std::cout << '\n';
}

void emit_ssd_read_distribution(std::size_t start, unsigned phase)
{
    const auto first = ssd_read_samples.begin() + start;
    const auto last = ssd_read_samples.end();
    const std::size_t n = ssd_read_samples.size() - start;
    if (!n) throw std::logic_error("Missing SSD-side read latency samples");
    const long double mean_ns = std::accumulate(first, last, 0.0L) / n;
    const auto rank99 = first + (n - n / 100 - 1);
    std::nth_element(first, rank99, last);
    std::ostringstream record;
    record << std::setprecision(std::numeric_limits<long double>::max_digits10);
    if (phase) record << "READTOLL_SSD_READ_SERVICE," << phase << ',';
    else record << "READTOLL_SSD_READ_SERVICE_ALL,";
    record << n << ',' << mean_ns / SIM_TIME_TO_MICROSECONDS_COEFF
           << ',' << static_cast<long double>(*rank99) / SIM_TIME_TO_MICROSECONDS_COEFF;
    std::cout << record.str() << std::endl;
}

// Both operation types start at receipt of the SQE. Read service ends at data
// readiness; write service ends at SSD completion before the CQE is returned.
void emit_mixed_io_distribution()
{
    const auto distribution = [](std::vector<std::uint64_t>& samples) {
        if (samples.empty()) throw std::logic_error("Missing mixed-replay service samples");
        const auto n = samples.size();
        const auto rank = samples.begin() + (n - n/100 - 1);
        const long double mean = std::accumulate(samples.begin(),samples.end(),0.0L)/n;
        std::nth_element(samples.begin(),rank,samples.end());
        return std::make_pair(mean/SIM_TIME_TO_MICROSECONDS_COEFF,
                              static_cast<long double>(*rank)/SIM_TIME_TO_MICROSECONDS_COEFF);
    };
    const auto writes = ssd_write_samples.empty() ? std::make_pair(0.0L, 0.0L)
                                                  : distribution(ssd_write_samples);
    auto all = ssd_read_samples;
    all.insert(all.end(),ssd_write_samples.begin(),ssd_write_samples.end());
    const auto pooled = distribution(all);
    // Sum the slowest requests across all passes in nanoseconds.
    std::sort(all.begin(), all.end(), std::greater<std::uint64_t>());
    const std::size_t n = all.size();
    std::uint64_t sum = 0;
    std::size_t i = 0;
    std::ostringstream exact;
    exact << "READTOLL_STRICT_NS," << ssd_read_samples.size() << ',' << ssd_write_samples.size();
    for (const unsigned d : {10000u, 100u, 20u, 10u, 1u}) {
        const auto k = n/d + (n%d != 0);
        for (; i < k; ++i) {
            if (all[i] > std::numeric_limits<std::uint64_t>::max()-sum)
                throw std::overflow_error("Pooled latency sum exceeds uint64 ns");
            sum += all[i];
        }
        exact << ',' << k << ',' << sum;
    }
    std::cout << exact.str() << std::endl;
    std::ostringstream line;
    line << std::setprecision(std::numeric_limits<long double>::max_digits10)
         << "READTOLL_MIXED_IO_ALL," << ssd_read_samples.size() << ',' << ssd_write_samples.size()
         << ',' << writes.first << ',' << writes.second << ',' << pooled.first << ',' << pooled.second
         << ',' << request_levels[0];
    // Same nearest-rank convention as P99, over all measured reads and writes.
    for (std::size_t denominator : {1000u, 10000u}) {
        const auto rank = all.begin() + (all.size() - all.size()/denominator - 1);
        std::nth_element(all.begin(), rank, all.end());
        line << ',' << static_cast<long double>(*rank)/SIM_TIME_TO_MICROSECONDS_COEFF;
    }
    std::cout << line.str() << std::endl;
}

void emit_maintenance_counts(unsigned phase)
{
    const auto end = SSD_Components::GC_and_WL_Unit_Base::READTOLL_passive_totals();
    const auto free_blocks_end = SSD_Components::GC_and_WL_Unit_Base::READTOLL_free_block_range();
    std::ostringstream line;
    line << "READTOLL_MAINTENANCE,phase=" << phase;
    // Include requests that completed after the last arrival in this phase.
    const auto group = [&](const char* name, const decltype(end.fg)& a, const decltype(end.fg)& b) {
        line << ',' << name << "_reads=" << b.reads - a.reads << ',' << name << "_passes=" << b.passes - a.passes
             << ',' << name << "_nominal_ns=" << b.nominal_ns - a.nominal_ns
             << ',' << name << "_applied_ns=" << b.applied_ns - a.applied_ns;
    };
    group("fg", maintenance_start.fg, end.fg);
    group("gc", maintenance_start.gc, end.gc);
    group("rr", maintenance_start.rr, end.rr);
    group("migration", maintenance_start.migration, end.migration);
    group("other", maintenance_start.other, end.other);
    line << ",gc_writes=" << end.gc_writes - maintenance_start.gc_writes
         << ",rr_writes=" << end.rr_writes - maintenance_start.rr_writes
         << ",gc_erases=" << end.gc_erases - maintenance_start.gc_erases
         << ",rr_erases=" << end.rr_erases - maintenance_start.rr_erases
         << ",rr_trigger_excess_passes=" << end.rr_trigger_excess_passes - maintenance_start.rr_trigger_excess_passes;
    const char* origin_names[] = {"initial", "gc", "rr", "migration", "other"};
    for (unsigned i = 0; i < origins.size(); ++i)
        line << ",last_" << origin_names[i] << "_reads=" << origins[i].reads
             << ",last_" << origin_names[i] << "_applied_ns=" << origins[i].applied_ns;
    line << ",fg_age_sum_millibake_h=" << fg_age_sum_millibake_h
         << ",free_blocks_min_begin=" << free_blocks_start.first << ",free_blocks_max_begin=" << free_blocks_start.second
         << ",free_blocks_min_end=" << free_blocks_end.first << ",free_blocks_max_end=" << free_blocks_end.second;
    std::cout << line.str() << std::endl;
}
}

void count_foreground_program_origin(unsigned origin, double bake_hours, std::uint64_t applied_ns)
{
    if (!phase_open || !current_phase || origin >= origins.size() || !std::isfinite(bake_hours) || bake_hours < 0)
        throw std::logic_error("Invalid foreground program origin or retention age");
    ++origins[origin].reads;
    origins[origin].applied_ns += applied_ns;
    fg_age_sum_millibake_h += static_cast<std::uint64_t>(std::llround(1000 * std::min(18., bake_hours)));
}

void count_ssd_write_service(std::uint64_t elapsed_ns)
{
    if (!phase_open || current_phase != 1)
        throw std::logic_error("Host write outside the first measured round");
    ssd_write_samples.push_back(elapsed_ns);
}

void count_ssd_read_service(std::uint64_t elapsed_ns, unsigned max_ldpc_level)
{
    if (!phase_open || !current_phase)
        throw std::logic_error("SSD-side read completed outside its measured replay");
    ssd_read_samples.push_back(elapsed_ns);
    if (ldpc_histogram_enabled()) ++request_levels.at(max_ldpc_level);
}

bool readonly_measurement()
{
    return current_phase != 0;
}

void begin_readonly_phase(unsigned phase, unsigned rounds)
{
    if (!readonly_phased_enabled()) return;
    const unsigned first_phase = initial_readonly_enabled() ? 1 : 0;
    if (phase_open || completed_phases >= rounds || phase != first_phase + completed_phases)
        throw std::logic_error("Unexpected ReadToll replay phase start");
    if (completed_phases == 0) {
        weak_layers = initial_weak_layers(Device_Parameter_Set::ReadTollInitialBlockPE,
                                          Device_Parameter_Set::ReadTollInitialPE,
                                          Device_Parameter_Set::ReadTollInitialBakeHours);
    }
    current_phase = phase;
    phase_open = true;
    foreground = {};
    maintenance_start = SSD_Components::GC_and_WL_Unit_Base::READTOLL_passive_totals();
    free_blocks_start = SSD_Components::GC_and_WL_Unit_Base::READTOLL_free_block_range();
    origins.fill(OriginReads{});
    fg_age_sum_millibake_h = 0;
    ssd_phase_begin = ssd_read_samples.size();
    start = device_totals();
}

void check_read_mapping_allocation(unsigned stream_id, std::uint64_t lpa)
{
    if (!readonly_measurement()) return;
    std::ostringstream message;
    message << "Replay phase " << current_phase << " would allocate an unmapped page: stream="
            << stream_id << " lpa=" << lpa;
    std::cerr << message.str() << std::endl;
    throw std::logic_error(message.str());
}

void count_internal_ldpc_level(unsigned level)
{
    if (current_phase && ldpc_histogram_enabled()) ++internal_levels.at(level);
}

void count_readonly_foreground(unsigned layer, unsigned level, std::uint64_t nominal_ns, std::uint64_t applied_ns)
{
    if (!phase_open)
        throw std::logic_error("Foreground NAND read outside a ReadToll replay phase");
    ++foreground.reads;
    if (current_phase && ldpc_histogram_enabled()) ++page_levels.at(level);
    if (weak_layers.at(layer)) {
        ++foreground.weak_reads;
        if (level >= 2) ++foreground.weak_escalated;
        foreground.weak_nominal += nominal_ns;
        foreground.weak_applied += applied_ns;
    }
}

void report_readonly_phase(unsigned phase, unsigned rounds)
{
    if (!readonly_phased_enabled()) return;
    if (!phase_open || phase != current_phase)
        throw std::logic_error("Unexpected ReadToll replay phase report");
    const auto end = device_totals();
    if (phase && (end.wl_runs != start.wl_runs || end.wl_pages != start.wl_pages ||
                  end.clearing_reads != start.clearing_reads))
        throw std::logic_error("NAND maintenance changed state during a ReadToll replay phase");
    if (phase == 0) {
        std::ostringstream digest;
        digest << std::hex << std::setfill('0') << std::setw(16)
               << SSD_Components::GC_and_WL_Unit_Base::Readonly_warm_fingerprint();
        std::cout << "READTOLL_RO_WARM," << digest.str() << '\n';
    }
    std::cout << "READTOLL_RO_DEVICE," << phase << ',' << foreground.reads << ',' << foreground.weak_reads
              << ',' << foreground.weak_escalated << ',' << end.fg_nominal - start.fg_nominal
              << ',' << end.fg_applied - start.fg_applied << ',' << end.internal_nominal - start.internal_nominal
              << ',' << end.internal_applied - start.internal_applied << ',' << end.gc_runs - start.gc_runs
              << ',' << end.gc_pages - start.gc_pages << ',' << end.refresh_runs - start.refresh_runs
              << ',' << end.refresh_pages - start.refresh_pages << ',' << foreground.weak_nominal
              << ',' << foreground.weak_applied << std::endl;
    emit_ssd_read_distribution(ssd_phase_begin, phase);
    if (phase == rounds) {
        emit_ssd_read_distribution(0, 0);
        if (first_round_writes_enabled()) emit_mixed_io_distribution();
    }
    if (phase == rounds && ldpc_histogram_enabled()) {
        emit_levels("request", request_levels);
        emit_levels("page", page_levels);
        emit_levels("internal", internal_levels);
    }
    report_migration_phase(phase);
    emit_maintenance_counts(phase);
    phase_open = false;
    ++completed_phases;
}
}
