#pragma once

#include "Retention.h"
#include <cstdint>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <unordered_map>
#include <vector>

namespace readtoll {
namespace retention {

// Time is expressed in equivalent bake hours for all retention calculations.
inline double infinity() { return std::numeric_limits<double>::infinity(); }
namespace detail {
inline double error_bits(double age, double weight, double power, double scale)
{
    return scale * std::pow(1.0 + age, power) * weight;
}

// On each calibrated six-hour interval the layer weight is linear. Even with
// decreasing weights, the product can cross the limit before its right end.
inline double first_crossing(double left, double right, double weight_left, double weight_right,
                             double power, double scale, double limit)
{
    if (error_bits(left, weight_left, power, scale) >= limit) return left;
    const double slope = (weight_right - weight_left) / (right - left);
    double peak = right;
    if (slope < 0) {
        // d[(1+t)^power * w(t)]/dt has the sign of power*w(t)+(1+t)*slope.
        const double derivative_at_left = power * weight_left + (1.0 + left) * slope;
        if (derivative_at_left <= 0) return infinity();
        peak = std::min(right, left - derivative_at_left / ((1.0 + power) * slope));
    }
    const auto bits_at = [&](double age) {
        return error_bits(age, weight_left + (age - left) * slope, power, scale);
    };
    if (bits_at(peak) < limit) return infinity();
    double low = left, high = peak;
    for (unsigned i = 0; i < 45; ++i) {
        const double middle = low + (high - low) * 0.5;
        if (bits_at(middle) >= limit) high = middle;
        else low = middle;
    }
    return high;
}

struct Lifetimes {
    std::array<double, LayerCount> layer;
    double weakest;
};

inline Lifetimes compute_lifetimes(unsigned pe)
{
    Lifetimes result;
    result.weakest = infinity();
    const double power = 1.19e-5 * pe + 0.567;
    const double scale = std::exp(log_block_error_scale(pe, 0));
    // Error counts are per 10,000 bits. PublishedLDPCMaxRBER is the shared
    // timing table's upper boundary, used here as the effective ECC limit.
    const double bit_limit = 10000.0 * PublishedLDPCMaxRBER;
    for (unsigned layer = 0; layer < LayerCount; ++layer) {
        double lifetime = infinity();
        double previous = layer_weight(pe, 0, layer);
        for (unsigned end = 6; end <= 18; end += 6) {
            const double next = layer_weight(pe, end, layer);
            lifetime = first_crossing(end - 6, end, previous, next, power, scale, bit_limit);
            if (std::isfinite(lifetime)) break;
            previous = next;
        }
        result.layer[layer] = lifetime;
        result.weakest = std::min(result.weakest, lifetime);
    }
    return result;
}

inline const Lifetimes& lifetimes(unsigned pe)
{
    // MQSim's event engine is single threaded. Batch runs are separate processes.
    static std::unordered_map<unsigned, Lifetimes> cache;
    const auto existing = cache.find(pe);
    if (existing != cache.end()) return existing->second;
    return cache.emplace(pe, compute_lifetimes(pe)).first->second;
}
} // namespace detail

inline double layer_deadline_hours(unsigned pe, unsigned layer)
{
    if (layer >= LayerCount) throw std::out_of_range("Invalid physical layer");
    return detail::lifetimes(pe).layer[layer];
}

inline double weakest_deadline_hours(unsigned pe) { return detail::lifetimes(pe).weakest; }

// Only valid pages with a completed program contribute to block expiry.
// Pair the program time and layer lifetime of the same page. An unwritten
// reservation has an infinite program time until its program completes.
template<class Valid, class Programmed, class Layer>
double earliest_valid_page_deadline(unsigned pages, const std::array<double, LayerCount>& lifetimes,
                                    Valid valid, Programmed programmed, Layer layer)
{
    double earliest = infinity();
    for (unsigned page = 0; page < pages; ++page) {
        if (!valid(page)) continue;
        const double stamp = programmed(page);
        if (std::isfinite(stamp)) earliest = std::min(earliest, stamp + lifetimes.at(layer(page)));
    }
    return earliest;
}

inline const std::array<double, LayerCount>& layer_lifetimes(unsigned pe) { return detail::lifetimes(pe).layer; }

} // namespace retention
} // namespace readtoll
