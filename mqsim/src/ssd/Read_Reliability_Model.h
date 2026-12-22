#ifndef READ_RELIABILITY_MODEL_H
#define READ_RELIABILITY_MODEL_H
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>
namespace SSD_Components {

    inline void Validate_error_model(uint64_t reference, double initial, double limit) {
        if (reference == 0 || !std::isfinite(initial) || !std::isfinite(limit)
            || initial < 0.0 || initial >= limit)
            throw std::invalid_argument("Error model requires N_ref > 0 and finite 0 <= initial FBC < limit FBC");
    }

    struct Clearing_Model_Parameters {
        // Reads to the refresh threshold without clearing.
        uint64_t read_reference = 25000;
        double refresh_fbc = 122.0;
        // The default wordline variation ratio is based on DEAR.
        double best_to_worst_read_ratio = 1.42;
        // Split each new error increment into irreversible and clearable components.
        double initial_fbc = 0.0, irreversible_fraction = 0.80;
        double clearing_residual_fraction = 0.90;
        // Clearing does not restore the last two physical pages.
        double side_effect_scale = 1.0;
        double side_effect_penultimate_fbc = 0.82;
        double side_effect_last_fbc = 1.23;
        // TLC requires an explicit page-to-wordline mapping.
        std::vector<unsigned int> page_to_wordline_map;
        double slope = 0.00488, base_increment = 0.003904, residual_increment = 0.000976;

        void Validate_and_derive() {
            Validate_error_model(read_reference, initial_fbc, refresh_fbc);
            const double max_read_reference = double(read_reference) * best_to_worst_read_ratio;
            if (!std::isfinite(best_to_worst_read_ratio) || best_to_worst_read_ratio < 1.0
                || !std::isfinite(max_read_reference))
                throw std::invalid_argument("WL_BEST_TO_WORST_READ_RATIO must be finite, >= 1 and imply a finite read reference");
            if (!std::isfinite(irreversible_fraction) || irreversible_fraction < 0.0 || irreversible_fraction > 1.0)
                throw std::invalid_argument("IRREVERSIBLE_FRACTION must be finite and in [0,1]");
            if (!std::isfinite(clearing_residual_fraction)
                || clearing_residual_fraction < 0.0 || clearing_residual_fraction > 1.0)
                throw std::invalid_argument("CLEARING_RESIDUAL_FRACTION must be finite and in [0,1]");
            if (!std::isfinite(side_effect_scale) || side_effect_scale < 0.0
                || !std::isfinite(side_effect_penultimate_fbc) || side_effect_penultimate_fbc < 0.0
                || !std::isfinite(side_effect_last_fbc) || side_effect_last_fbc < 0.0)
                throw std::invalid_argument("Clearing side-effect parameters must be finite and non-negative");
            slope = (refresh_fbc - initial_fbc) / double(read_reference);
            base_increment = irreversible_fraction * slope;
            residual_increment = (1.0 - irreversible_fraction) * slope;
            const double min_slope = (refresh_fbc - initial_fbc) / max_read_reference;
            if (!std::isfinite(slope) || slope <= 0.0 || !std::isfinite(base_increment)
                || !std::isfinite(residual_increment) || !std::isfinite(min_slope) || min_slope <= 0.0)
                throw std::invalid_argument("Configured error model implies invalid derived increments");
        }
    };
}
#include "Page_Dynamic_Reliability.h"
#endif
