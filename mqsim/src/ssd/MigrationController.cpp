#include "MigrationController.h"
#include "MigrationPolicy.h"
#include "GC_and_WL_Unit_Base.h"
#include "../sim/Engine.h"
#include <deque>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace readtoll {

namespace {
// Record policy operations without adding an artificial delay to NAND events.
struct Counters {
    std::uint64_t refs = 0, windows = 0, scan = 0, normal = 0, urgent = 0, insertions = 0;
    std::uint64_t locations = 0, probes = 0, frontiers = 0, wakeups = 0, observations = 0;
    std::uint64_t weights = 0, comparisons = 0;
} totals, previous;
bool admission_open = false;
using GC = SSD_Components::GC_and_WL_Unit_Base;
SSD_Components::ReadTollMigrationTotals previous_media{};

struct Work {
    std::function<void()> select;
    std::function<void()> finish;
};
class MetadataEngine : public MQSimEngine::Sim_Object {
public:
    MetadataEngine() : Sim_Object("ReadToll.MigrationMetadata") {}
    void Start_simulation() override {}
    void Validate_simulation_config() override {}
    void enqueue(Work job) {
        jobs.push_back(std::move(job));
        if (!active) {
            active = true;
            Simulator->Register_sim_event(Simulator->Time(), this);
        }
    }
    void Execute_simulator_event(MQSimEngine::Sim_Event* event) override {
        if (event->Type == 0) {
            jobs.front().select();
            Simulator->Register_sim_event(Simulator->Time(), this, nullptr, 1);
        } else {
            auto done = std::move(jobs.front().finish);
            jobs.pop_front();
            done();
            active = !jobs.empty();
            if (active) Simulator->Register_sim_event(Simulator->Time(), this);
        }
    }
    bool active = false, dispatch_queued = false, selecting = false;
    std::function<void()> selected_read;
private:
    std::deque<Work> jobs;
};
MetadataEngine& controller() { static MetadataEngine engine; return engine; }

void track_rank_work()
{
    const auto& stats = migration_policy().stats();
    totals.weights = stats.rank_weight_evaluations;
    totals.comparisons = stats.rank_comparisons;
}
}

void submit_migration_metadata(std::function<MigrationWindowWork()> track, std::function<void()> release)
{
    // Keep the arrival order of host requests with the same timestamp.
    const auto previous_queries = migration_policy().stats().location_queries;
    const auto work = track();
    totals.refs += work.page_refs;
    totals.windows += work.windows;
    totals.scan += work.scan_entries;
    totals.locations += migration_policy().stats().location_queries - previous_queries;
    track_rank_work();
    release();
}

void request_migration_dispatch()
{
    if (!admission_open || !migration_policy().has_dispatchable()) return;
    auto& engine = controller();
    if (engine.dispatch_queued) return;
    engine.dispatch_queued = true;
    engine.enqueue({[]() {
        auto& ctl = controller();
        const auto probes_before = migration_policy().stats().dispatch_probes;
        ctl.selecting = true;
        if (admission_open) GC::READTOLL_dispatch_migrations();
        ctl.selecting = false;
        const auto probes = migration_policy().stats().dispatch_probes - probes_before;
        totals.probes += probes;
        ++totals.wakeups;
        track_rank_work();
    }, []() {
        auto& ctl = controller();
        auto selected = std::move(ctl.selected_read);
        ctl.selected_read = nullptr;
        ctl.dispatch_queued = false;
        if (selected) selected();
    }});
}

void set_migration_admission(bool open)
{
    admission_open = open && migration_policy().enabled();
    if (admission_open) request_migration_dispatch();
}

void count_migration_frontier() { ++totals.frontiers; }

void queue_migration_observation(std::function<void()> update)
{
    ++totals.observations;
    update();
    track_rank_work();
}

void after_migration_selection(std::function<void()> submit)
{
    auto& ctl = controller();
    if (!ctl.selecting || ctl.selected_read) throw std::logic_error("Unexpected ReadToll source read outside selection");
    ctl.selected_read = std::move(submit);
}

void count_migration_step(bool urgent, bool host_waiting)
{
    if (urgent) ++totals.urgent; else ++totals.normal;
    if (host_waiting) ++totals.insertions;
}

void report_migration_phase(unsigned phase)
{
    if (!migration_policy().enabled()) return;
    const auto m = GC::READTOLL_migration_totals();
    if (m.inflight || controller().active || migration_policy().inflight_count())
        throw std::logic_error("ReadToll migration/metadata still in flight after round drain");
    std::cout << "READTOLL_MIGRATION,phase=" << phase << ",k=" << migration_policy().window_length()
              << ",reads=" << m.reads - previous_media.reads << ",writes=" << m.writes - previous_media.writes
              << ",committed=" << m.committed - previous_media.committed << ",aborted=" << m.aborted - previous_media.aborted
              << ",source_ldpc_ns=" << m.source_ldpc_ns - previous_media.source_ldpc_ns
              << ",read_array_ns=" << m.read_array_ns - previous_media.read_array_ns
              << ",program_array_ns=" << m.program_array_ns - previous_media.program_array_ns
              << ",read_bytes=" << m.read_bytes - previous_media.read_bytes << ",write_bytes=" << m.write_bytes - previous_media.write_bytes
              << ",inflight=" << m.inflight << ",peak_inflight=" << m.peak_inflight
              << ",host_page_refs=" << totals.refs - previous.refs << ",windows=" << totals.windows - previous.windows
              << ",scan_entries=" << totals.scan - previous.scan
              << ",mapping_queries=" << totals.locations - previous.locations << ",dispatch_probes=" << totals.probes - previous.probes
              << ",frontier_probes=" << totals.frontiers - previous.frontiers << ",dispatch_wakeups=" << totals.wakeups - previous.wakeups
              << ",score_updates=" << totals.observations - previous.observations
              << ",rank_weights=" << totals.weights - previous.weights << ",rank_comparisons=" << totals.comparisons - previous.comparisons
              << ",normal_steps=" << totals.normal - previous.normal << ",urgent_steps=" << totals.urgent - previous.urgent
              << ",busy_insertions=" << totals.insertions - previous.insertions;
    std::cout << ",cross_block_committed=" << m.cross_block_committed - previous_media.cross_block_committed
              << ",sequential_gc_frontier_committed=" << m.sequential_gc_frontier_committed - previous_media.sequential_gc_frontier_committed;
    std::cout << std::endl;
    const auto& stats = migration_policy().stats();
    std::cout << "READTOLL_POLICY admissions=" << stats.admissions
              << " windows=" << stats.windows
              << " peak_entries=" << stats.peak_window_entries
              << " peak_compact_bytes=" << stats.peak_compact_bytes
              << " wide_windows=" << stats.wide_windows << '\n';
    previous = totals;
    previous_media = m;
}
}
