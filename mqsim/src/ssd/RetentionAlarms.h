#pragma once
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <utility>

namespace readtoll {

// One calendar per purpose. A block entering the page-refresh queue never
// consumes its conventional block-refresh alarm. Time is in bake hours.
template<class BlockId>
class BlockAlarms {
    struct Scheduled { unsigned generation; double hours; };
    std::map<BlockId,Scheduled> by_block;
    std::set<std::pair<double,BlockId>> by_time;
public:
    struct Fired { BlockId block; unsigned generation; };

    void forget(BlockId block) {
        const auto old = by_block.find(block);
        if (old == by_block.end()) return;
        by_time.erase({old->second.hours,block});
        by_block.erase(old);
    }

    void arm(BlockId block, unsigned generation, double hours) {
        const auto old = by_block.find(block);
        if (old != by_block.end()) {
            if (old->second.generation == generation && old->second.hours <= hours) return;
            forget(block);
        }
        if (std::isfinite(hours)) {
            by_block.emplace(block,Scheduled{generation,hours});
            by_time.emplace(hours,block);
        }
    }

    // A new program replaces B.last_prog_time, even when it postpones an alarm.
    void replace(BlockId block, unsigned generation, double hours) {
        forget(block);
        arm(block, generation, hours);
    }

    double next() const {
        return by_time.empty() ? std::numeric_limits<double>::infinity() : by_time.begin()->first;
    }

    bool take(double now, Fired& fired) {
        if (by_time.empty() || by_time.begin()->first > now) return false;
        const auto id = by_time.begin()->second;
        const auto scheduled = by_block.find(id);
        fired = {id,scheduled->second.generation};
        by_block.erase(scheduled);
        by_time.erase(by_time.begin());
        return true;
    }
};

enum class HardRefreshAction { Rearm, WaitForCopy, Start };
inline HardRefreshAction hard_refresh_action(double earliest_valid_deadline, double now, bool pinned)
{
    if (!std::isfinite(earliest_valid_deadline) || earliest_valid_deadline > now) return HardRefreshAction::Rearm;
    return pinned ? HardRefreshAction::WaitForCopy : HardRefreshAction::Start;
}
}
