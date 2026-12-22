#ifndef ECC_READ_RETRY_INTEGRATION_H
#define ECC_READ_RETRY_INTEGRATION_H
#include "NVM_Transaction_Flash_RD.h"
#include "Stats.h"
#include "../exec/Device_Parameter_Set.h"
#include <iomanip>
namespace SSD_Components {
// All policies use the same physical read classification and page-FBC lookup.
// This is a simulation tier model, not an ECC decoder or a measured retry law.
template<class Block>
inline void Configure_ecc_read(NVM_Transaction_Flash_RD* read, Block& block, sim_time_type base_tR) {
    if (read->retry_decided) { PRINT_ERROR("ECC retry tier decided more than once") }
    read->retry_decided = true;
    read->retry_base_read_time = base_tR;
    read->retry_erase_generation = block.Erase_count;
    if (read->Is_active_clearing) read->read_operation_kind = Read_Operation_Kind::CLEARING;
    else if (read->Source == Transaction_Source_Type::USERIO)
        // Includes foreground read-modify-write update reads. A retry is still
        // internal to this one NAND transaction, never another host operation.
        read->read_operation_kind = Read_Operation_Kind::FOREGROUND;
    else if (read->Is_readtoll_migration) read->read_operation_kind = Read_Operation_Kind::OTHER_INTERNAL;
    else if (read->Source == Transaction_Source_Type::GC_WL && !read->cacheEj)
        read->read_operation_kind = block.Is_read_refresh ? Read_Operation_Kind::RR_MIGRATION : Read_Operation_Kind::GC_MIGRATION;
    else if (read->Source == Transaction_Source_Type::MAPPING) read->read_operation_kind = Read_Operation_Kind::METADATA;
    else read->read_operation_kind = Read_Operation_Kind::OTHER_INTERNAL;
    if (read->readtoll_ldpc_level) {
        read->extra_retry_count = read->readtoll_ldpc_level - 1;
        read->read_pass_count = read->readtoll_ldpc_level;
        // The initial tR is charged once. ReadToll supplies the extra time for all later attempts.
        read->read_service_pass_count = 1;
        return;
    }
    read->retry_fbc_at_start = block.dynamic_error_state.Page_fbc(read->Address.PageID, block.Read_count, Device_Parameter_Set::ErrorStateModel);
    read->extra_retry_count = read->read_operation_kind == Read_Operation_Kind::FOREGROUND
        ? Device_Parameter_Set::ECCRetry.Extra_retries(read->retry_fbc_at_start, Device_Parameter_Set::ErrorStateModel.refresh_fbc) : 0;
    read->read_pass_count = 1 + read->extra_retry_count;
    read->read_service_pass_count = Device_Parameter_Set::ECCRetry.add_latency
        ? read->read_pass_count : 1;
    if (Device_Parameter_Set::ECCRetry.enabled && Device_Parameter_Set::ECCRetry.debug_logging) {
        std::cout << std::setprecision(17) << "ECC_READ_START channel=" << read->Address.ChannelID
            << " chip=" << read->Address.ChipID << " die=" << read->Address.DieID << " plane=" << read->Address.PlaneID
            << " block=" << read->Address.BlockID << " page=" << read->Address.PageID
            << " generation=" << block.Erase_count << " reads=" << block.Read_count
            << " kind=" << static_cast<unsigned int>(read->read_operation_kind) << " fbc=" << read->retry_fbc_at_start
            << " ratio=" << read->retry_fbc_at_start / Device_Parameter_Set::ErrorStateModel.refresh_fbc
            << " retries=" << read->extra_retry_count << " passes=" << read->read_pass_count
            << " service_passes=" << read->read_service_pass_count
            << " base_tR_ns=" << base_tR << " time_ns=" << Simulator->Time() << std::endl;
    }
}
inline void Record_completed_ecc_read(NVM_Transaction_Flash_RD* read) {
    const bool uses_ldpc = read->readtoll_ldpc_level != 0;
    if (!read->retry_decided || read->read_pass_count != 1 + read->extra_retry_count
        || read->extra_retry_count > (uses_ldpc ? 6u : 3u)
        || (uses_ldpc && read->read_pass_count != read->readtoll_ldpc_level)
        || read->read_service_pass_count != (!uses_ldpc && Device_Parameter_Set::ECCRetry.add_latency ? read->read_pass_count : 1)) {
        PRINT_ERROR("Invalid ECC read completion accounting")
    }
    Stats::Total_completed_physical_read_transactions += read->read_pass_count;
    switch (read->read_operation_kind) {
    case Read_Operation_Kind::FOREGROUND:
        ++Stats::Foreground_NAND_base_reads;
        Stats::Extra_retry_reads += read->extra_retry_count;
        ++Stats::Foreground_retry_bins[read->extra_retry_count];
        Stats::Retry_extra_read_service_time += uses_ldpc ? read->readtoll_ldpc_applied_ns :
            (read->read_service_pass_count - 1) * read->retry_base_read_time;
        break;
    case Read_Operation_Kind::CLEARING: ++Stats::Internal_clearing_reads; break;
    case Read_Operation_Kind::RR_MIGRATION: ++Stats::Internal_rr_reads; break;
    case Read_Operation_Kind::GC_MIGRATION: ++Stats::Internal_gc_reads; break;
    case Read_Operation_Kind::METADATA: ++Stats::Internal_metadata_reads; break;
    default: ++Stats::Internal_other_reads; break;
    }
}
}
#endif
