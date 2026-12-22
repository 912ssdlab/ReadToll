#pragma once

#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

namespace readtoll {

constexpr unsigned LayerCount = 258;
// Indexed by P/E anchor (1, 1500), equivalent bake hours (0, 6, 12, 18), layer.
using LayerWeights = std::array<std::array<std::array<double, LayerCount>, 4>, 2>;

inline LayerWeights load_layer_weights(const std::string& path)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open layer weights: " + path);

    std::string line;
    std::getline(input, line);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.compare(0, 3, "\xEF\xBB\xBF") == 0) line.erase(0, 3);
    if (line != "layer,pe1_0h,pe1_6h,pe1_12h,pe1_18h,pe1500_0h,pe1500_6h,pe1500_12h,pe1500_18h")
        throw std::runtime_error("Unexpected layer weight header in " + path);

    LayerWeights table{};
    std::array<bool, LayerCount> seen{};
    unsigned line_number = 1;
    while (std::getline(input, line)) {
        ++line_number;
        std::istringstream row(line);
        row.imbue(std::locale::classic());
        unsigned layer;
        if (!(row >> layer) || layer >= LayerCount || seen[layer])
            throw std::runtime_error("Invalid or duplicate layer at " + path + ":" + std::to_string(line_number));
        seen[layer] = true;
        for (auto& wear : table) {
            for (auto& age : wear) {
                char comma;
                double& value = age[layer];
                if (!(row >> comma) || comma != ',' || !(row >> value) ||
                    !std::isfinite(value) || value <= 0)
                    throw std::runtime_error("Invalid layer weight at " + path + ":" + std::to_string(line_number));
            }
        }
        row >> std::ws;
        if (!row.eof())
            throw std::runtime_error("Extra field at " + path + ":" + std::to_string(line_number));
    }
    if (input.bad()) throw std::runtime_error("Cannot read layer weights: " + path);
    for (unsigned layer = 0; layer < LayerCount; ++layer)
        if (!seen[layer]) throw std::runtime_error("Missing layer " + std::to_string(layer) + " in " + path);
    return table;
}

// All controllers share one immutable profile. Set READTOLL_LAYER_WEIGHTS
// before constructing a controller when running outside the repository root.
inline const LayerWeights& layer_weights()
{
    static const LayerWeights table = []() {
        const char* path = std::getenv("READTOLL_LAYER_WEIGHTS");
        return load_layer_weights(path && *path ? path : "modeling data/layer_weights.csv");
    }();
    return table;
}

} // namespace readtoll
