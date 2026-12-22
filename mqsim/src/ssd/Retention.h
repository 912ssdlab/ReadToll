#pragma once
#include "LayerWeights.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace readtoll {

constexpr double PublishedLDPCMaxRBER = 0.013;

// Wear changes the block error rate even above the last layer-weight anchor.
inline double log_block_error_scale(unsigned pe, double bake_hours)
{
    return (1.19e-5 * pe + .567) * std::log1p(bake_hours) + 4.66e-5 * std::pow(pe, 1.158) + 2.154;
}

inline double layer_weight(unsigned pe, double bake_hours, unsigned layer)
{
    if (!std::isfinite(bake_hours) || bake_hours < 0 || bake_hours > 18 || layer >= LayerCount)
        throw std::out_of_range("ReadToll layer or retention age outside the model");
    const unsigned low = std::min(2u, static_cast<unsigned>(bake_hours / 6));
    const double age_fraction = (bake_hours - 6 * low) / 6;
    const unsigned layer_pe = std::max(1u, std::min(pe, 1500u));
    const double wear_fraction = (layer_pe - 1) / 1499.0;
    const auto& weights = layer_weights();
    double profiles[2];
    for (unsigned endpoint = 0; endpoint < 2; ++endpoint) {
        const double left = weights[endpoint][low][layer];
        const double right = weights[endpoint][low+1][layer];
        profiles[endpoint] = left + age_fraction * (right - left);
    }
    return profiles[0] + wear_fraction * (profiles[1] - profiles[0]);
}

struct ReadEstimate {
    double block_rber, layer_rber;
    unsigned level, extra_us;
};

// The first LDPC level is included in the native read cost.
inline unsigned ldpc_extra_us(unsigned tier)
{
    static const std::array<unsigned, 7> costs_us{{85, 194, 327, 484, 665, 870, 1099}};
    return costs_us.at(tier) - costs_us[0];
}

// The calibrated block model predicts errors per 10,000 bits.
inline ReadEstimate estimate_read(unsigned pe, double hours, unsigned layer)
{
    const double block = std::exp(log_block_error_scale(pe, hours)) / 10000.0;
    const double rate = block * layer_weight(pe, hours, layer);
    if (!std::isfinite(rate) || rate < 0)
        throw std::out_of_range("Invalid modeled raw bit error rate");
    static const std::array<double, 6> limits{{.005, .006, .008, .009, .010, .012}};
    // The last tier gives a lower bound for rates above the measured range.
    const unsigned tier = static_cast<unsigned>(std::upper_bound(limits.begin(), limits.end(), rate) - limits.begin());
    return {block, rate, tier + 1, ldpc_extra_us(tier)};
}

// Rank by the initial mean RBER across blocks. The sum gives the same order.
inline std::array<bool, LayerCount> initial_weak_layers(
    const std::vector<unsigned>& block_pe, unsigned uniform_pe, double initial_hours)
{
    std::map<unsigned, std::size_t> blocks;
    for (unsigned pe : block_pe) ++blocks[pe];
    if (blocks.empty()) blocks[uniform_pe] = 1;

    std::array<std::pair<double, unsigned>, LayerCount> rank{};
    for (unsigned layer = 0; layer < LayerCount; ++layer) {
        double sum = 0;
        for (const auto& group : blocks)
            sum += group.second * estimate_read(group.first, initial_hours, layer).layer_rber;
        rank[layer] = std::make_pair(sum, layer);
    }
    std::sort(rank.begin(), rank.end());
    constexpr unsigned count = (LayerCount + 3) / 4;
    std::array<bool, LayerCount> weak{};
    for (unsigned i = LayerCount - count; i < LayerCount; ++i)
        weak[rank[i].second] = true;
    return weak;
}
} // namespace readtoll
