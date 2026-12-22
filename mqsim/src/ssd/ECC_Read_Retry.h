#ifndef ECC_READ_RETRY_H
#define ECC_READ_RETRY_H

#include <cmath>
#include <stdexcept>

namespace SSD_Components {
    // A simulation assumption: target-page FBC bands choose extra array reads.
    // This does not model ECC decoding, LDPC iterations, or error correction.
    struct ECC_Retry_Parameters {
        bool enabled = false;
        // Simulation assumption: modeled retry counts/disturb remain even when time is omitted.
        bool add_latency = true;
        double thresholds[3] = {0.70, 0.80, 0.90};
        // Per-read diagnostics are independent of maintenance lifecycle logs.
        bool debug_logging = false;

        void Validate() const {
            if (!std::isfinite(thresholds[0]) || !std::isfinite(thresholds[1])
                || !std::isfinite(thresholds[2]) || !(0.0 < thresholds[0])
                || !(thresholds[0] < thresholds[1]) || !(thresholds[1] < thresholds[2])
                || !(thresholds[2] < 1.0))
                throw std::invalid_argument("ECC retry thresholds must be finite and satisfy 0 < threshold_1 < threshold_2 < threshold_3 < 1");
        }

        unsigned int Extra_retries(double fbc, double refresh_threshold) const {
            if (!enabled) return 0;
            if (!std::isfinite(fbc) || !std::isfinite(refresh_threshold) || refresh_threshold <= 0.0)
                throw std::invalid_argument("ECC retry requires finite page FBC and a positive finite refresh threshold");
            // Compare in FBC units to preserve inclusive boundaries without a
            // division rounding 0.70 to just below the configured band edge.
            unsigned int retries = 0;
            for (unsigned int band = 0; band < 3; ++band)
                if (fbc >= thresholds[band] * refresh_threshold) ++retries;
            // At/above the maintenance threshold, the existing maintenance
            // policy remains responsible. Retry never grows beyond this table.
            return retries;
        }
    };
}

#endif
