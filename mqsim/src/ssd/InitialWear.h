#pragma once

#include <cstddef>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace readtoll {

// prxy_0_94x_block_pe.csv contains one block P/E count per line.
// The first 8,192 rows cover blocks 0..511 of each of the 16 planes.
// The next 8,192 rows cover blocks 512..1023 in the same plane order.
// Return counts in channel, chip, die, plane, block order.
inline std::vector<unsigned> load_initial_wear(const std::string& path)
{
    constexpr std::size_t planes = 4 * 2 * 2 * 1;
    constexpr std::size_t half_plane = 512;
    constexpr std::size_t half_device = planes * half_plane;
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open block wear profile: " + path);
    std::vector<unsigned> wear(2 * half_device);
    std::string line;
    for (std::size_t row = 0; row < wear.size(); ++row) {
        if (!std::getline(file, line)) throw std::runtime_error("Incomplete block wear profile");
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line.find_first_not_of("0123456789") != std::string::npos)
            throw std::invalid_argument("Invalid P/E count at row " + std::to_string(row + 1));
        unsigned pe = 0;
        for (char digit : line) {
            pe = 10 * pe + (digit - '0');
            if (pe >= 10000) throw std::out_of_range("Block P/E count exceeds the device limit");
        }
        const auto plane = (row % half_device) / half_plane;
        const auto block = (row / half_device) * half_plane + row % half_plane;
        wear[plane * 2 * half_plane + block] = pe;
    }
    return wear;
}

} // namespace readtoll
