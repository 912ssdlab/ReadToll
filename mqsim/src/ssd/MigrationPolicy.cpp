#include "MigrationPolicy.h"
#include "Retention.h"
#include "ReadHistory.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <list>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace readtoll {
namespace {
using PageKey = history::Key;
typedef std::tuple<std::uint64_t, std::uint64_t, PageKey> QueueKey;
const unsigned UrgentExtraUs = 242;
const unsigned MaxDispatchProbes = 16;

struct PendingPage {
    MigrationCandidate candidate;
    std::uint64_t sequence = 0;
    bool awaiting_frontier = false;
    std::list<PageKey>::iterator deferred_position;

    unsigned priority() const
    {
        return (candidate.urgent ? 0u : 2u) + (candidate.quartile == 4 ? 0u : 1u);
    }

    QueueKey queue_key() const
    {
        const std::uint64_t score = std::max<std::uint64_t>(candidate.model_extra_us, candidate.accrued_extra_us);
        return QueueKey(std::numeric_limits<std::uint64_t>::max() - score, sequence, PageKey(candidate.stream, candidate.lpa));
    }
};

unsigned quartile_from_rank(unsigned lower_count)
{
    // Partition all 258 ranks into four consecutive groups.
    if (lower_count < 65) return 1;
    if (lower_count < 130) return 2;
    if (lower_count < 194) return 3;
    return 4;
}
}

struct MigrationPolicy::State {
    typedef std::map<PageKey, PendingPage> Pending;
    State(std::uint64_t length, std::uint64_t timeout) : k(length), idle_reset_ns(timeout) {}
    const std::uint64_t k, idle_reset_ns;
    MigrationStats counters;
    Resolver resolve;
    history::ReadHistory windows;
    unsigned completed = 0;
    bool has_last_read = false;
    std::uint64_t last_read_ns = 0;
    std::uint64_t window_reads = 0, window_start_ns = 0, window_duration_ns = 0;
    std::uint64_t scan_work = 0, next_sequence = 0;
    Pending pending;
    std::array<std::set<QueueKey>, 4> order;
    std::list<PageKey> deferred;
    std::array<QueueKey, 4> cursor;
    std::array<bool, 4> has_cursor{};
    unsigned resume_band = 0;
    std::map<PageKey, MigrationCandidate> inflight;
    bool dispatching = false;

    // Cache layer quartiles by wear and retention-age interval.
    struct Profile {
        double hours = -1, last_miss_hours = -1, max_slope = 0;
        unsigned misses = 0;
        std::array<unsigned char, LayerCount> quartiles;
        std::array<double, LayerCount> margin;
    };
    std::map<unsigned, std::array<Profile, 3>> profiles;

    void cancel(Pending::iterator it, std::uint64_t& reason)
    {
        if (it == pending.end()) return;
        if (it->second.awaiting_frontier) deferred.erase(it->second.deferred_position);
        else order[it->second.priority()].erase(it->second.queue_key());
        pending.erase(it);
        ++reason;
    }

    void expire_idle(std::uint64_t now_ns)
    {
        if (!has_last_read || !idle_reset_ns || now_ns < last_read_ns || now_ns - last_read_ns < idle_reset_ns) return;
        ++counters.idle_resets;
        counters.cancelled_idle += pending.size();
        pending.clear();
        deferred.clear();
        for (auto& queue : order) queue.clear();
        has_cursor.fill(false);
        resume_band = 0;
        windows.clear();
        completed = 0;
        window_reads = window_duration_ns = scan_work = 0;
        has_last_read = false;
    }

    void reconcile(const PageKey& key, const MigrationLocation& location, unsigned charged_us,
                   bool charge_read, bool has_forecast)
    {
        if (inflight.count(key)) return;
        auto it = pending.find(key);
        if (it != pending.end() && it->second.candidate.ppa != location.ppa) {
            cancel(it, counters.cancelled_stale);
            it = pending.end();
        }
        if (location.quartile < 3 || location.quartile > 4 ||
            (!location.model_extra_us && !location.next_extra_us && (has_forecast || it == pending.end()))) {
            cancel(it, counters.cancelled_risk);
            return;
        }
        const bool newly_admitted = it == pending.end();
        unsigned previous_band = 4;
        if (newly_admitted) {
            it = pending.emplace(key, PendingPage()).first;
            PendingPage& page = it->second;
            page.sequence = ++next_sequence;
            page.candidate.stream = key.first;
            page.candidate.lpa = key.second;
            page.candidate.ppa = location.ppa;
            ++counters.admissions;
            counters.peak_pending = std::max<std::uint64_t>(counters.peak_pending, pending.size());
        } else {
            previous_band = it->second.priority();
            if (!it->second.awaiting_frontier) order[previous_band].erase(it->second.queue_key());
        }
        MigrationCandidate& c = it->second.candidate;
        c.quartile = location.quartile;
        c.model_extra_us = location.model_extra_us;
        if (charge_read) {
            ++counters.charged_reads;
            counters.charged_extra_us += charged_us;
            c.accrued_extra_us += charged_us;
        }
        const bool urgent = std::max<std::uint64_t>(c.model_extra_us, c.accrued_extra_us) >= UrgentExtraUs;
        if (!c.urgent && urgent) {
            if (newly_admitted) ++counters.admitted_urgent;
            else ++counters.promotions;
        }
        c.urgent = urgent;
        if (it->second.awaiting_frontier) return;
        const unsigned band = it->second.priority();
        order[band].insert(it->second.queue_key());
        if (band < previous_band && band < resume_band) {
            resume_band = band;
            has_cursor[band] = false;
        }
    }

    void retry_deferred()
    {
        if (deferred.empty()) return;
        for (const auto& key : deferred) {
            auto& page = pending.at(key);
            page.awaiting_frontier = false;
            order[page.priority()].insert(page.queue_key());
        }
        deferred.clear();
        resume_band = 0;
        has_cursor.fill(false);
    }

    void roll_window(std::uint64_t now_ns)
    {
        ++counters.windows;
        if (completed < 3) ++completed;
        window_duration_ns = now_ns - window_start_ns;
        window_start_ns = now_ns;
        window_reads = 0;
        scan_work = completed == 3 ? windows.size() : 0;
        counters.window_entries_scanned += scan_work;
        if (windows.wide()) ++counters.wide_windows;
        const auto hot = windows.close();
        // Remove cold pages even when the new hot set is empty.
        for (auto it = pending.begin(); it != pending.end();) {
            const auto entry = it++;
            if (!windows.hot(entry->first)) cancel(entry, counters.cancelled_cold);
        }
        for (const auto& key : hot) {
            ++counters.hot_page_windows;
            if (!resolve || inflight.count(key)) continue;
            MigrationLocation loc;
            ++counters.location_queries;
            if (resolve(key.first, key.second, loc)) reconcile(key, loc, 0, false, true);
            else cancel(pending.find(key), counters.cancelled_stale);
        }
        retry_deferred();
    }
};

MigrationPolicy::MigrationPolicy(std::uint64_t length, std::uint64_t idle_ns) : state(new State(length, idle_ns))
{
    // Validate the shared profile before the first I/O reaches the scheduler.
    layer_weights();
}
MigrationPolicy::~MigrationPolicy() = default;
bool MigrationPolicy::enabled() const { return state->k != 0; }
std::uint64_t MigrationPolicy::window_length() const { return state->k; }
std::uint64_t MigrationPolicy::last_window_duration_ns() const { return state->window_duration_ns; }
std::uint64_t MigrationPolicy::last_window_work() const { return state->scan_work; }
std::uint64_t MigrationPolicy::pending_count() const { return state->pending.size(); }
bool MigrationPolicy::has_dispatchable() const
{
    return state->pending.size() > state->deferred.size();
}
void MigrationPolicy::frontiers_changed() { state->retry_deferred(); }
std::uint64_t MigrationPolicy::inflight_count() const { return state->inflight.size(); }
const MigrationStats& MigrationPolicy::stats() const { return state->counters; }
void MigrationPolicy::set_resolver(Resolver resolver) { state->resolve = std::move(resolver); }

bool MigrationPolicy::is_hot(unsigned stream, std::uint64_t lpa) const
{
    return state->windows.hot(PageKey(stream, lpa));
}

bool MigrationPolicy::host_read(unsigned stream, std::uint64_t lpa, std::uint64_t now_ns)
{
    if (!enabled()) return false;
    state->expire_idle(now_ns);
    if (!state->has_last_read) state->window_start_ns = now_ns;
    state->has_last_read = true;
    state->last_read_ns = now_ns;
    ++state->counters.host_page_reads;
    state->windows.insert(PageKey(stream, lpa));
    auto& stats = state->counters;
    stats.peak_window_entries = std::max<std::uint64_t>(stats.peak_window_entries, state->windows.size());
    stats.peak_compact_bytes = std::max<std::uint64_t>(stats.peak_compact_bytes, state->windows.compact_bytes());
    if (++state->window_reads != state->k) return false;
    state->roll_window(now_ns);
    return true;
}

void MigrationPolicy::host_write(unsigned stream, std::uint64_t lpa)
{
    if (!enabled()) return;
    ++state->counters.host_page_writes;
    const PageKey key(stream, lpa);
    state->windows.erase(key);
    state->cancel(state->pending.find(key), state->counters.cancelled_write);
    // In-flight migrations recheck the mapping at completion.
}

void MigrationPolicy::foreground_read(unsigned stream, std::uint64_t lpa, std::uint64_t ppa,
                                     unsigned quartile, unsigned model_extra_us, unsigned applied_extra_us)
{
    if (!is_hot(stream, lpa)) return;
    MigrationLocation loc;
    loc.ppa = ppa;
    loc.quartile = quartile;
    loc.model_extra_us = model_extra_us;
    state->reconcile(PageKey(stream, lpa), loc, applied_extra_us, true, false);
}

unsigned MigrationPolicy::quartile(unsigned pe, double hours, unsigned layer)
{
    if (!std::isfinite(hours) || hours < 0 || hours > 18 || layer >= LayerCount)
        throw std::out_of_range("ReadToll migration quartile outside layer/age table");
    const unsigned wear = std::max(1u, std::min(pe, 1500u));
    auto weight_at = [&](double age, unsigned i) {
        ++state->counters.rank_weight_evaluations;
        return layer_weight(wear, age, i);
    };
    const unsigned segment = std::min(2u, static_cast<unsigned>(hours / 6));
    State::Profile& profile = state->profiles[wear][segment];
    if (profile.hours == hours) return profile.quartiles[layer];
    if (profile.hours < 0) {
        for (unsigned i = 0; i < LayerCount; ++i) {
            const double left = weight_at(6 * segment, i);
            const double right = weight_at(6 * (segment + 1), i);
            profile.max_slope = std::max(profile.max_slope, std::abs(right - left) / 6);
        }
    } else {
        // Two layer weights can converge by at most twice the maximum slope times elapsed age.
        const double guard = 64 * std::numeric_limits<double>::epsilon() * LayerCount;
        if (profile.margin[layer] > 2 * profile.max_slope * std::abs(hours - profile.hours) + guard)
            return profile.quartiles[layer];
        if (++profile.misses < 16 && profile.last_miss_hours != hours) {
            profile.last_miss_hours = hours;
            const double target = weight_at(hours, layer);
            unsigned rank = 0;
            for (unsigned i = 0; i < LayerCount; ++i) {
                const double value = weight_at(hours, i);
                ++state->counters.rank_comparisons;
                rank += value < target || (value == target && i < layer);
            }
            return quartile_from_rank(rank);
        }
    }
    std::array<std::pair<double, unsigned>, LayerCount> weights;
    for (unsigned i = 0; i < LayerCount; ++i)
        weights[i] = std::make_pair(weight_at(hours, i), i);
    std::sort(weights.begin(), weights.end(), [&](const std::pair<double,unsigned>& a, const std::pair<double,unsigned>& b) {
        ++state->counters.rank_comparisons;
        return a < b;
    });
    const unsigned ends[] = {65, 130, 194, LayerCount};
    for (unsigned rank = 0; rank < LayerCount; ++rank) {
        const auto& item = weights[rank];
        const unsigned q = quartile_from_rank(rank);
        double gap = std::numeric_limits<double>::infinity();
        if (q > 1) gap = item.first - weights[ends[q-2] - 1].first;
        if (q < 4) gap = std::min(gap, weights[ends[q-1]].first - item.first);
        profile.quartiles[item.second] = static_cast<unsigned char>(q);
        profile.margin[item.second] = gap;
    }
    profile.hours = hours;
    profile.last_miss_hours = -1;
    profile.misses = 0;
    return profile.quartiles[layer];
}

bool MigrationPolicy::dispatch(std::uint64_t now_ns, const Dispatch& try_start)
{
    if (state->dispatching) return false;
    state->expire_idle(now_ns);
    if (!has_dispatchable()) return false;
    struct DispatchGuard {
        bool& busy;
        explicit DispatchGuard(bool& b) : busy(b) { busy = true; }
        ~DispatchGuard() { busy = false; }
    } guard(state->dispatching);
    // Resume at the next candidate if this dispatch reaches its probe limit.
    unsigned probes_left = MaxDispatchProbes;
    const auto dispatch_bands = state->order.size();
    while (state->resume_band < dispatch_bands) {
        const unsigned band = state->resume_band;
        auto& queue = state->order[band];
        const auto pos = state->has_cursor[band] ? queue.upper_bound(state->cursor[band]) : queue.begin();
        if (pos == queue.end()) {
            state->has_cursor[band] = false;
            ++state->resume_band;
            continue;
        }
        if (!probes_left) return false;
        --probes_left;
        const QueueKey mark = *pos;
        state->cursor[band] = mark;
        state->has_cursor[band] = true;
        const PageKey key = std::get<2>(mark);
        const MigrationCandidate candidate = state->pending.at(key).candidate;
        ++state->counters.dispatch_probes;
        const auto result = try_start(candidate);
        auto it = state->pending.find(key);
        const bool same = it != state->pending.end() && it->second.sequence == std::get<1>(mark);
        if (result == DispatchResult::Started) {
            if (same) {
                state->order[it->second.priority()].erase(it->second.queue_key());
                state->pending.erase(it);
            }
            state->inflight[key] = candidate;
            if (candidate.urgent) ++state->counters.started_urgent;
            else ++state->counters.started_normal;
            state->resume_band = 0;
            state->has_cursor.fill(false);
            return true;
        }
        if (result == DispatchResult::Stale && same)
            state->cancel(it, state->counters.cancelled_stale);
        if (result == DispatchResult::Busy) ++state->counters.busy_probes;
        if (result == DispatchResult::NoDestination) {
            ++state->counters.no_destination_probes;
            if (same) {
                auto& page = it->second;
                state->order[page.priority()].erase(page.queue_key());
                page.awaiting_frontier = true;
                page.deferred_position = state->deferred.insert(state->deferred.end(), key);
            }
        }
    }
    state->resume_band = 0;
    return false;
}

void MigrationPolicy::finish(unsigned stream, std::uint64_t lpa, std::uint64_t source_ppa, bool success)
{
    const auto it = state->inflight.find(PageKey(stream, lpa));
    if (it == state->inflight.end() || it->second.ppa != source_ppa) return;
    if (!success) ++state->counters.failed;
    else if (it->second.urgent) ++state->counters.completed_urgent;
    else ++state->counters.completed_normal;
    state->inflight.erase(it);
    if (success) frontiers_changed();
}

} // namespace readtoll

namespace readtoll {
MigrationPolicy& migration_policy() {
    static MigrationPolicy policy;
    return policy;
}
}
