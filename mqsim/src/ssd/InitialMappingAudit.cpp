#include "InitialMappingAudit.h"
#include "Address_Mapping_Unit_Page_Level.h"
#include "GC_and_WL_Unit_Base.h"
#include "ReplayPhase.h"
#include "NVMe_Page_Segments.h"
#include "../exec/SSD_Device.h"
#include "../host/ASCII_Trace_Definition.h"
#include "../utils/StringTools.h"
#include <algorithm>
#include <array>
#include <cerrno>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace readtoll {
const PrefillLayout& prefill_layout()
{
    static const PrefillLayout layout = [] {
        PrefillLayout value;
        const char* mode = std::getenv("READTOLL_PREFILL_LAYOUT");
        if (!mode) return value;
        value.enabled = true;
        value.randomized = !std::strcmp(mode, "randomized");
        if (!value.randomized && std::strcmp(mode, "original"))
            throw std::invalid_argument("READTOLL_PREFILL_LAYOUT must be original or randomized");
        const char* seed = std::getenv("READTOLL_PREFILL_SEED");
        if (!seed || !*seed || std::strspn(seed, "0123456789") != std::strlen(seed))
            throw std::invalid_argument("READTOLL_PREFILL_SEED must be an unsigned decimal integer");
        errno = 0;
        value.seed = std::strtoull(seed, nullptr, 10);
        if (errno) throw std::invalid_argument("READTOLL_PREFILL_SEED exceeds uint64 range");
        return value;
    }();
    return layout;
}

namespace {
bool verified = false;

void report_maintenance_layout(SSD_Components::FTL& ftl, LHA_type start, LHA_type end, stream_id_type stream)
{
    const auto& flash = Device_Parameter_Set::Flash_Parameters;
    if (Device_Parameter_Set::Flash_Channel_Count != 4 || Device_Parameter_Set::Chip_No_Per_Channel != 2 ||
        flash.Die_No_Per_Chip != 2 || flash.Plane_No_Per_Die != 1 || flash.Block_No_Per_Plane != 1024 ||
        flash.Page_No_Per_Block != 774 || Device_Parameter_Set::ReadTollInitialBlockPE.size() != 16384)
        throw std::logic_error("ReadToll requires the evaluated SSD geometry and wear input");
    uint64_t data_pages = 0, mapping_pages = 0, used_data_blocks = 0, free_blocks = 0, second_half_free_blocks = 0;
    const auto& layout = prefill_layout();
    std::array<uint64_t, 258> valid_by_layer{};
    uint64_t block_count_hash = 14695981039346656037ULL;
    const auto mix = [&](uint64_t word) {
        block_count_hash = (block_count_hash ^ word) * 1099511628211ULL;
    };
    unsigned min_free = flash.Block_No_Per_Plane, max_free = 0;
    uint64_t first_half_pe_hash = 14695981039346656037ULL, second_half_pe_hash = first_half_pe_hash;
    for (unsigned c = 0; c < Device_Parameter_Set::Flash_Channel_Count; ++c)
    for (unsigned ch = 0; ch < Device_Parameter_Set::Chip_No_Per_Channel; ++ch)
    for (unsigned d = 0; d < flash.Die_No_Per_Chip; ++d) {
        const NVM::FlashMemory::Physical_Page_Address address(c, ch, d, 0);
        auto* plane = ftl.BlockManager->Get_plane_bookkeeping_entry(address);
        const auto nfree = plane->Get_free_block_pool_size();
        free_blocks += nfree;
        min_free = std::min(min_free, nfree);
        max_free = std::max(max_free, nfree);
        for (const auto& item : plane->Free_block_pool)
            second_half_free_blocks += item.second->BlockID >= 512;
        for (unsigned b = 0; b < flash.Block_No_Per_Plane; ++b) {
            const auto& block = plane->Blocks[b];
            if (block.Erase_count != block.Initial_erase_count || block.Current_page_write_index < block.Invalid_page_count)
                throw std::logic_error("Unexpected erase or invalid page count during maintenance initialization");
            auto& hash = b < 512 ? first_half_pe_hash : second_half_pe_hash;
            hash = (hash ^ block.Initial_erase_count) * 1099511628211ULL;
            if (!block.Current_page_write_index) continue;
            const auto valid = block.Current_page_write_index - block.Invalid_page_count;
            if (block.Holds_mapping_data) mapping_pages += valid;
            else {
                ++used_data_blocks;
                data_pages += valid;
                if (layout.enabled) {
                    // Check full blocks even when every page is invalid.
                    if (block.Holds_RAID_data || block.Current_page_write_index != flash.Page_No_Per_Block)
                        throw std::logic_error("Unexpected prefill block type or size");
                    mix(c); mix(ch); mix(d); mix(address.PlaneID); mix(b); mix(valid);
                    unsigned live = 0;
                    for (unsigned pg = 0; pg < block.Current_page_write_index; ++pg) {
                        const bool invalid = (block.Invalid_page_bitmap[pg / 64] >> (pg % 64)) & 1ULL;
                        if (!layout.randomized && invalid != (pg >= valid))
                            throw std::logic_error("Nonsequential original prefill");
                        if (invalid) continue;
                        ++valid_by_layer.at(block.dynamic_error_state.page_to_wordline.at(pg));
                        ++live;
                    }
                    if (live != valid) throw std::logic_error("Prefill bitmap and block count disagree");
                }
            }
        }
    }
    if (layout.enabled) {
        // Check all live mappings, including pages absent from the trace.
        auto* mapping = dynamic_cast<SSD_Components::Address_Mapping_Unit_Page_Level*>(ftl.Address_Mapping_Unit);
        if (!mapping) throw std::logic_error("Prefill audit requires page-level mapping");
        uint64_t mapped = 0;
        const auto n = mapping->Get_logical_pages_count(stream);
        for (LPA_type lpa = 0; lpa < n; ++lpa) {
            page_status_type mask = 0;
            if (mapping->Inspect_initialized_data_page(stream, lpa, mask)) ++mapped;
        }
        if (mapped != data_pages) throw std::logic_error("Prefill GMT and valid data page counts disagree");
        std::cout << std::dec << "READTOLL_PREFILL_SUMMARY," << (layout.randomized ? "randomized" : "original")
                  << ',' << layout.seed << ',' << used_data_blocks << ',' << data_pages << ',' << block_count_hash << '\n';
        for (unsigned layer = 0; layer < valid_by_layer.size(); ++layer)
            std::cout << "READTOLL_PREFILL_LAYER," << layer << ',' << valid_by_layer[layer] << '\n';
    }
    std::cout << "READTOLL_MAINT_INITIAL_LAYOUT start_lsa=" << start << " end_lsa=" << end
        << " logical_pages=" << ftl.Address_Mapping_Unit->Get_logical_pages_count(stream)
        << " gc_soft_blocks=" << ftl.GC_and_WL_Unit->Get_minimum_number_of_free_pages_before_GC()
        << " gc_hard_blocks=" << ftl.GC_and_WL_Unit->READTOLL_gc_hard_block_threshold()
        << " valid_data_pages=" << data_pages << " mapping_valid_pages=" << mapping_pages
        << " prefilled_data_blocks=" << used_data_blocks << " free_blocks=" << free_blocks
        << " min_free_blocks_per_plane=" << min_free << " max_free_blocks_per_plane=" << max_free
        << " extension_free_blocks=" << second_half_free_blocks << " legacy_pe_fingerprint=" << first_half_pe_hash
        << " extension_pe_fingerprint=" << second_half_pe_hash << std::endl;
}

uint64_t trace_number(const std::string& token)
{
    // Trace generation uses C base-0 unsigned parsing. Fail on malformed input.
    char* end = nullptr;
    errno = 0;
    const uint64_t number = std::strtoull(token.c_str(), &end, 0);
    if (errno || end == token.c_str() || *end || token.front() == '-')
        throw std::invalid_argument("Invalid initial-coverage trace number: " + token);
    return number;
}
}

void audit_initialized_mapping(SSD_Device& device, const std::string& trace,
                              LHA_type start, LHA_type end, stream_id_type stream)
{
    verified = false;
    if (Device_Parameter_Set::Address_Mapping != SSD_Components::Flash_Address_Mapping_Type::PAGE_LEVEL ||
        !Device_Parameter_Set::Ideal_Mapping_Table || end <= start)
        throw std::invalid_argument("Initial mapping audit requires ReadToll page-level ideal mapping and an NVMe sector range");
    auto* ftl = dynamic_cast<SSD_Components::FTL*>(device.Firmware);
    auto* mapping = ftl ? dynamic_cast<SSD_Components::Address_Mapping_Unit_Page_Level*>(ftl->Address_Mapping_Unit) : nullptr;
    if (!mapping) throw std::logic_error("Initialized page-level FTL is unavailable");
    report_maintenance_layout(*ftl, start, end, stream);
    const unsigned sectors_per_page = device.Get_no_of_LHAs_in_an_NVM_write_unit();
    if (!sectors_per_page || sectors_per_page > 64) throw std::logic_error("Invalid page sector count");
    std::ifstream input(trace);
    if (!input) throw std::runtime_error("Cannot open initial-coverage trace: " + trace);
    std::unordered_map<LPA_type, page_status_type> requested;
    std::vector<std::string> fields;
    std::string line;
    while (std::getline(input, line)) {
        if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
        Utils::Helper_Functions::Remove_cr(line);
        fields.clear();
        Utils::Helper_Functions::Tokenize(line, ASCIILineDelimiter, fields);
        if (fields.size() != ASCIIItemsPerLine) throw std::invalid_argument("Invalid initial-coverage trace row");
        if (fields[ASCIITraceTypeColumn] == ASCIITraceWriteCode) continue;
        if (fields[ASCIITraceTypeColumn] != ASCIITraceReadCode) throw std::invalid_argument("Invalid trace operation");
        const LHA_type raw_lba = trace_number(fields[ASCIITraceAddressColumn]);
        const auto lba = SSD_Components::nvme_command_lba(uint32_t(raw_lba), uint32_t(raw_lba >> 32));
        const auto sectors = SSD_Components::nvme_command_sectors(uint32_t(trace_number(fields[ASCIITraceSizeColumn])));
        SSD_Components::for_each_nvme_page(lba, sectors, start, end, sectors_per_page,
            [&](LPA_type lpa, page_status_type mask, unsigned) { requested[lpa] |= mask; });
    }
    if (!input.eof()) throw std::runtime_error("Failed to read complete initial-coverage trace");

    uint64_t mapped_pages = 0, all_sectors = 0, mapped_sectors = 0;
    std::vector<LPA_type> examples;
    for (const auto& item : requested) {
        page_status_type written = 0;
        if (mapping->Inspect_initialized_data_page(stream, item.first, written)) {
            ++mapped_pages;
            mapped_sectors += count_sector_no_from_status_bitmap(item.second & written);
        } else if (examples.size() < 8) {
            examples.push_back(item.first);
        }
        all_sectors += count_sector_no_from_status_bitmap(item.second);
    }
    const auto missing = requested.size() - mapped_pages;
    std::cout << "READTOLL_INITIAL_COVERAGE," << requested.size() << ',' << mapped_pages << ',' << missing
              << ',' << all_sectors << ',' << mapped_sectors << ',' << all_sectors - mapped_sectors << '\n';
    if (missing) {
        std::sort(examples.begin(), examples.end());
        std::cout << "READTOLL_INITIAL_MISSING";
        for (auto lpa : examples) std::cout << ',' << lpa;
        std::cout << '\n';
    }
    std::ostringstream digest;
    digest << std::hex << std::setw(16) << std::setfill('0')
           << SSD_Components::GC_and_WL_Unit_Base::Readonly_warm_fingerprint();
    std::cout << "READTOLL_RO_INITIAL," << digest.str() << std::endl;
    if (initial_readonly_enabled()) {
        const char* expected = std::getenv("READTOLL_EXPECT_INITIAL_FINGERPRINT");
        if (!expected || digest.str() != expected)
            throw std::runtime_error("Initial physical-state fingerprint does not match the audit");
        if (missing) throw std::runtime_error("Measurement requires all requested LPAs to have live initial mappings");
        verified = true;
    }
}

void require_verified_initial_mapping()
{
    if (!verified) throw std::logic_error("The first replay phase requires a verified initial mapping");
    verified = false;
}
}
