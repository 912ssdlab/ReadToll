#ifndef PAGE_DYNAMIC_RELIABILITY_H
#define PAGE_DYNAMIC_RELIABILITY_H

#include "Read_Reliability_Model.h"
#include "../nvm_chip/flash_memory/FlashTypes.h"
#include <limits>
#include <map>
#include <random>
#include <vector>

namespace SSD_Components {
    // MLC's two-page group is the existing MQSim lower/upper-page convention
    // (Flash_Chip::Get_command_execution_latency uses pageID % 2). This source
    // tree provides no TLC physical WL layout, so never infer pageID / 3.
    inline std::vector<unsigned int> Build_page_to_wordline_map(
        Flash_Technology_Type technology, unsigned int page_count,
        const std::vector<unsigned int>& explicit_map = std::vector<unsigned int>()) {
        if (page_count == 0) throw std::invalid_argument("A block must contain physical pages");
        if (!explicit_map.empty()) {
            if (explicit_map.size() != page_count)
                throw std::invalid_argument("PAGE_TO_WL_MAP must contain exactly pages_per_block entries");
            return explicit_map;
        }
        if (technology == Flash_Technology_Type::TLC)
            throw std::invalid_argument("TLC requires an explicit PAGE_TO_WL_MAP; MQSim has no physical TLC WL map");
        std::vector<unsigned int> result(page_count);
        if (technology != Flash_Technology_Type::SLC && technology != Flash_Technology_Type::MLC)
            throw std::invalid_argument("Unsupported flash technology for page-to-WL mapping");
        for (unsigned int page = 0; page < page_count; ++page)
            result[page] = technology == Flash_Technology_Type::MLC ? page / 2 : page;
        return result;
    }

    struct Page_Dynamic_Error_State {
        double initial_read_limit = 0.0;
        uint64_t program_read_count = 0;
        double initial_fbc = 0.0;
        double cleared_fbc = 0.0;
        double extra_fbc = 0.0;
        bool valid = false;
    };

    struct Dynamic_Clear_Prediction {
        bool safe = false;
        bool positive_benefit = false;
        double max_fbc = 0.0;
        double min_limit = std::numeric_limits<double>::infinity();
        unsigned int bottleneck_page = std::numeric_limits<unsigned int>::max();
        double removed_fbc = 0.0;
        double added_side_effect_fbc = 0.0;
    };

    // Simulator-side page state, not a claim about controller metadata cost.
    // Read_count lives ONLY in Block_Pool_Slot_Type. No per-page read counter is
    // advanced on ordinary reads; cached_min_limit makes that path constant time.
    struct Block_Dynamic_Error_State {
        static const unsigned int No_page = std::numeric_limits<unsigned int>::max();
        std::vector<Page_Dynamic_Error_State> pages;
        std::vector<unsigned int> page_to_wordline;
        std::vector<double> wordline_read_limits;
        double cached_min_limit = std::numeric_limits<double>::infinity();
        unsigned int cached_bottleneck_page = No_page;
        unsigned int valid_page_count = 0;

        void Initialize(const Clearing_Model_Parameters& parameters,
            const std::vector<unsigned int>& mapping, std::mt19937& generator) {
            if (mapping.empty()) throw std::invalid_argument("Physical page-to-WL mapping cannot be empty");
            page_to_wordline = mapping;
            // Compact explicit WL identifiers without assuming contiguous IDs.
            std::map<unsigned int, unsigned int> compact;
            for (unsigned int page = 0; page < mapping.size(); ++page) {
                auto position = compact.find(mapping[page]);
                if (position == compact.end()) {
                    const unsigned int slot = static_cast<unsigned int>(compact.size());
                    compact.insert(std::make_pair(mapping[page], slot));
                    page_to_wordline[page] = slot;
                } else page_to_wordline[page] = position->second;
            }
            std::uniform_real_distribution<double> draw(1.0, parameters.best_to_worst_read_ratio);
            wordline_read_limits.resize(compact.size());
            double smallest = std::numeric_limits<double>::infinity();
            for (double& limit : wordline_read_limits) { limit = draw(generator); smallest = std::min(smallest, limit); }
            for (double& limit : wordline_read_limits)
                limit = limit == smallest ? double(parameters.read_reference)
                    : double(parameters.read_reference) * (limit / smallest);
            pages.assign(mapping.size(), Page_Dynamic_Error_State());
            for (unsigned int page = 0; page < pages.size(); ++page)
                pages[page].initial_read_limit = wordline_read_limits[page_to_wordline[page]];
            Reset(parameters.initial_fbc);
        }

        // Erase changes exposure and error state, never the physical WL draw.
        void Reset(double initial = 0.0) {
            for (auto& page : pages) {
                page.program_read_count = 0;
                page.initial_fbc = initial;
                page.cleared_fbc = page.extra_fbc = 0.0;
                page.valid = false;
            }
            valid_page_count = 0;
            cached_min_limit = std::numeric_limits<double>::infinity();
            cached_bottleneck_page = No_page;
        }

        uint64_t Exposure(unsigned int page, uint64_t reads) const {
            // A late event cannot invent negative exposure on a newly programmed page.
            return reads >= pages.at(page).program_read_count ? reads - pages[page].program_read_count : 0;
        }
        double Growth(unsigned int page, const Clearing_Model_Parameters& parameters) const {
            const auto& state = pages.at(page);
            return (parameters.refresh_fbc - state.initial_fbc) / state.initial_read_limit;
        }
        double Total_growth(unsigned int page, uint64_t reads, const Clearing_Model_Parameters& parameters) const {
            const auto& state = pages.at(page);
            // Evaluate from cumulative exposure rather than repeated tiny additions.
            // The normalized weakest WL reaches T exactly at N_ref, without drift.
            return (parameters.refresh_fbc - state.initial_fbc)
                * (double(Exposure(page, reads)) / state.initial_read_limit);
        }
        double Page_base(unsigned int page, uint64_t reads, const Clearing_Model_Parameters& parameters) const {
            return pages.at(page).initial_fbc + parameters.irreversible_fraction * Total_growth(page, reads, parameters);
        }
        double Page_disturb(unsigned int page, uint64_t reads, const Clearing_Model_Parameters& parameters) const {
            return (1.0 - parameters.irreversible_fraction) * Total_growth(page, reads, parameters)
                - pages.at(page).cleared_fbc;
        }
        static double Resolve_threshold_roundoff(double fbc, uint64_t reads, double limit,
            double growth, double threshold) {
            const double tolerance = 64.0 * std::numeric_limits<double>::epsilon()
                * std::max(1.0, std::max(std::fabs(fbc), std::fabs(threshold)));
            if (!std::isfinite(fbc) || std::fabs(fbc - threshold) > tolerance) return fbc;
            // F0 + g*(n-program) - cleared + extra is algebraically equal to
            // T + g*(n-dynamic_limit). Only near T, use the latter expression
            // so cancellation cannot disagree with the cached threshold test.
            // Preserve the sign if the tiny offset itself rounds back to T.
            // Above-threshold values remain unbounded; this is not an FBC cap.
            const double offset = double(reads) - limit;
            const double resolved = threshold + growth * offset;
            if (offset < 0.0 && resolved >= threshold)
                return std::nextafter(threshold, -std::numeric_limits<double>::infinity());
            if (offset > 0.0 && resolved <= threshold)
                return std::nextafter(threshold, std::numeric_limits<double>::infinity());
            return resolved;
        }
        double Page_fbc(unsigned int page, uint64_t reads, const Clearing_Model_Parameters& parameters) const {
            const auto& state = pages.at(page);
            const double fbc = state.initial_fbc + Total_growth(page, reads, parameters) - state.cleared_fbc + state.extra_fbc;
            return Resolve_threshold_roundoff(fbc, reads, Dynamic_limit(page, parameters),
                Growth(page, parameters), parameters.refresh_fbc);
        }
        double Dynamic_limit(unsigned int page, const Clearing_Model_Parameters& parameters) const {
            const auto& state = pages.at(page);
            return double(state.program_read_count) + state.initial_read_limit
                + (state.cleared_fbc - state.extra_fbc) / Growth(page, parameters);
        }
        bool Is_side_effect_page(unsigned int page) const { return page < pages.size() && page + 2 >= pages.size(); }
        bool Has_valid_data() const { return valid_page_count != 0; }
        bool Due(uint64_t reads) const { return Has_valid_data() && double(reads) >= cached_min_limit; }

        void Rebuild_cache(const Clearing_Model_Parameters& parameters) {
            cached_min_limit = std::numeric_limits<double>::infinity();
            cached_bottleneck_page = No_page;
            valid_page_count = 0;
            for (unsigned int page = 0; page < pages.size(); ++page) if (pages[page].valid) {
                ++valid_page_count;
                const double limit = Dynamic_limit(page, parameters);
                if (limit < cached_min_limit) { cached_min_limit = limit; cached_bottleneck_page = page; }
            }
        }
        void Program(unsigned int page, uint64_t reads, const Clearing_Model_Parameters& parameters) {
            auto& state = pages.at(page);
            const bool replaced_minimum = state.valid && page == cached_bottleneck_page;
            if (!state.valid) ++valid_page_count;
            state.program_read_count = reads;
            state.initial_fbc = parameters.initial_fbc;
            state.cleared_fbc = state.extra_fbc = 0.0;
            state.valid = true;
            if (replaced_minimum) Rebuild_cache(parameters);
            else {
                const double limit = Dynamic_limit(page, parameters);
                if (limit < cached_min_limit) { cached_min_limit = limit; cached_bottleneck_page = page; }
            }
        }
        void Invalidate(unsigned int page, const Clearing_Model_Parameters& parameters) {
            auto& state = pages.at(page);
            if (!state.valid) return;
            state.valid = false;
            --valid_page_count;
            if (page == cached_bottleneck_page) Rebuild_cache(parameters);
        }
        double Maximum_fbc(uint64_t reads, const Clearing_Model_Parameters& parameters) const {
            double maximum = 0.0;
            for (unsigned int page = 0; page < pages.size(); ++page)
                if (pages[page].valid) maximum = std::max(maximum, Page_fbc(page, reads, parameters));
            return maximum;
        }
        unsigned int Bottleneck(uint64_t reads, const Clearing_Model_Parameters& parameters) const {
            unsigned int worst = No_page;
            double maximum = -std::numeric_limits<double>::infinity();
            for (unsigned int page = 0; page < pages.size(); ++page) if (pages[page].valid) {
                const double fbc = Page_fbc(page, reads, parameters);
                if (fbc > maximum) { maximum = fbc; worst = page; }
            }
            return worst;
        }
        double Side_effect(unsigned int page, const Clearing_Model_Parameters& parameters) const {
            if (!Is_side_effect_page(page)) return 0.0;
            const double anchor = page + 1 == pages.size() ? parameters.side_effect_last_fbc
                : parameters.side_effect_penultimate_fbc;
            return anchor * (parameters.refresh_fbc / 1160.0) * parameters.side_effect_scale;
        }

        // Recovery uses the PRE-clearing exposure. The caller increments the
        // block's one physical-read counter once on successful NAND completion;
        // that new exposure supplies the clearing read's ordinary disturbance.
        void Complete_clear(uint64_t reads_before, const Clearing_Model_Parameters& parameters) {
            for (unsigned int page = 0; page < pages.size(); ++page) {
                auto& state = pages[page];
                // The fixed physical collateral action applies even without a
                // host mapping. Invalid pages remain excluded from the cache;
                // a later real program initializes that page's state anew.
                if (Is_side_effect_page(page)) state.extra_fbc += Side_effect(page, parameters);
                else if (state.valid) {
                    const double available = std::max(0.0, Page_disturb(page, reads_before, parameters));
                    state.cleared_fbc += (1.0 - parameters.clearing_residual_fraction) * available;
                }
            }
            Rebuild_cache(parameters);
        }
        Dynamic_Clear_Prediction Predict_clear(uint64_t reads_before, const Clearing_Model_Parameters& parameters,
            uint64_t pending_reads = 0) const {
            Dynamic_Clear_Prediction result;
            if (!Has_valid_data() || pending_reads == std::numeric_limits<uint64_t>::max()
                || reads_before >= std::numeric_limits<uint64_t>::max() - pending_reads) return result;
            const uint64_t reads_after = reads_before + pending_reads + 1;
            result.safe = true;
            for (unsigned int page = 0; page < pages.size(); ++page) if (pages[page].valid) {
                const auto& state = pages[page];
                const double removed = Is_side_effect_page(page) ? 0.0
                    : (1.0 - parameters.clearing_residual_fraction)
                        * std::max(0.0, Page_disturb(page, reads_before, parameters));
                // Bound already-issued reads regardless of whether they complete
                // before or after clearing: credit recovery only at current n,
                // but charge all their growth and worst-case last-page effects.
                const double side_effect = Side_effect(page, parameters) * (double(pending_reads) + 1.0);
                // Use the same arithmetic ordering as Complete_clear followed
                // by Page_fbc/Dynamic_limit, including near-T cancellation.
                const double new_cleared = state.cleared_fbc + removed;
                const double new_extra = state.extra_fbc + side_effect;
                const double growth = Growth(page, parameters);
                const double limit = double(state.program_read_count) + state.initial_read_limit
                    + (new_cleared - new_extra) / growth;
                const double raw_fbc = state.initial_fbc + Total_growth(page, reads_after, parameters)
                    - new_cleared + new_extra;
                const double fbc = Resolve_threshold_roundoff(raw_fbc, reads_after, limit,
                    growth, parameters.refresh_fbc);
                result.removed_fbc += removed;
                result.added_side_effect_fbc += side_effect;
                result.safe = result.safe && fbc < parameters.refresh_fbc;
                result.max_fbc = std::max(result.max_fbc, fbc);
                if (limit < result.min_limit) { result.min_limit = limit; result.bottleneck_page = page; }
            }
            // Aggregate valid-page recovery must exceed aggregate collateral FBC.
            // This is a deterministic benefit test, not a fitted utility function.
            result.positive_benefit = result.removed_fbc > result.added_side_effect_fbc;
            return result;
        }
        // All issued reads still contribute growth. Only reads actually targeting
        // the last physical page contribute collateral effects. Their recovery
        // is not credited because their order relative to the new clear is not
        // guaranteed. Crediting current recovery and charging all future growth
        // is therefore conservative for either order, without inventing an
        // additional last-page read for every ordinary queued read.
        Dynamic_Clear_Prediction Predict_clear_adaptive(uint64_t reads_before,
            const Clearing_Model_Parameters& parameters, uint64_t pending_reads = 0,
            uint64_t pending_last_page_reads = 0) const {
            Dynamic_Clear_Prediction result;
            if (!Has_valid_data() || pending_last_page_reads > pending_reads
                || pending_reads == std::numeric_limits<uint64_t>::max()
                || reads_before >= std::numeric_limits<uint64_t>::max() - pending_reads) return result;
            const uint64_t reads_after = reads_before + pending_reads + 1;
            result.safe = true;
            for (unsigned int page = 0; page < pages.size(); ++page) if (pages[page].valid) {
                const auto& state = pages[page];
                const double removed = Is_side_effect_page(page) ? 0.0
                    : (1.0 - parameters.clearing_residual_fraction)
                        * std::max(0.0, Page_disturb(page, reads_before, parameters));
                const double side_effect = Side_effect(page, parameters)
                    * (double(pending_last_page_reads) + 1.0);
                const double new_cleared = state.cleared_fbc + removed;
                const double new_extra = state.extra_fbc + side_effect;
                const double growth = Growth(page, parameters);
                const double limit = double(state.program_read_count) + state.initial_read_limit
                    + (new_cleared - new_extra) / growth;
                const double raw_fbc = state.initial_fbc + Total_growth(page, reads_after, parameters)
                    - new_cleared + new_extra;
                const double fbc = Resolve_threshold_roundoff(raw_fbc, reads_after, limit,
                    growth, parameters.refresh_fbc);
                result.removed_fbc += removed;
                result.added_side_effect_fbc += side_effect;
                result.safe = result.safe && fbc < parameters.refresh_fbc;
                result.max_fbc = std::max(result.max_fbc, fbc);
                if (limit < result.min_limit) { result.min_limit = limit; result.bottleneck_page = page; }
            }
            // Retained as a diagnostic. Adaptive policy execution additionally
            // compares the bottleneck read-limit gain and physical I/O costs.
            result.positive_benefit = result.removed_fbc > result.added_side_effect_fbc;
            return result;
        }
    };
}
#endif
