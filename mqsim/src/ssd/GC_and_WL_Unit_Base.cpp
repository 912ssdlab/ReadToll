#include "GC_and_WL_Unit_Base.h"
#include "../exec/Device_Parameter_Set.h"
#include "ECC_Read_Retry_Integration.h"
#include "Retention.h"
#include "RetentionClock.h"
#include "ReplayPhase.h"
#include "InitialMappingAudit.h"
#include "MigrationPolicy.h"
#include "MigrationController.h"
#include <sstream>
#include "Address_Mapping_Unit_Page_Level_And_RAID.h"
#include "Data_Cache_Manager_Flash_RAID.h"

namespace SSD_Components
{
	GC_and_WL_Unit_Base* GC_and_WL_Unit_Base::_my_instance;

	ReadTollPassiveTotals GC_and_WL_Unit_Base::READTOLL_passive_totals()
	{
		return _my_instance->readtoll_passive;
	}

	std::pair<unsigned,unsigned> GC_and_WL_Unit_Base::READTOLL_free_block_range()
	{
		auto* gc = _my_instance;
		unsigned low = gc->block_no_per_plane, high = 0;
		for (unsigned c = 0; c < gc->channel_count; ++c)
		for (unsigned ch = 0; ch < gc->chip_no_per_channel; ++ch)
		for (unsigned d = 0; d < gc->die_no_per_chip; ++d)
		for (unsigned p = 0; p < gc->plane_no_per_die; ++p) {
			const auto size = gc->block_manager->plane_manager[c][ch][d][p].Get_free_block_pool_size();
			low = std::min(low, size);
			high = std::max(high, size);
		}
		return std::make_pair(low, high);
	}

	uint64_t GC_and_WL_Unit_Base::Readonly_warm_fingerprint()
	{
		return _my_instance->block_manager->Readonly_warm_fingerprint(_my_instance->flash_controller);
	}
	
	GC_and_WL_Unit_Base::GC_and_WL_Unit_Base(const sim_object_id_type& id,
		Address_Mapping_Unit_Base* address_mapping_unit, Flash_Block_Manager_Base* block_manager, TSU_Base* tsu, NVM_PHY_ONFI* flash_controller,
		GC_Block_Selection_Policy_Type block_selection_policy, GC_Age_Mode_Type gc_age_mode,
		unsigned int gc_d_choices, unsigned int gc_random_seed, bool gc_debug_logging,
		double gc_threshold, bool preemptible_gc_enabled, double gc_hard_threshold,
		unsigned int channel_count, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die,
		unsigned int block_no_per_plane, unsigned int page_no_per_block, unsigned int sector_no_per_page, 
		bool use_copyback, double rho, unsigned int max_ongoing_gc_reqs_per_plane, bool dynamic_wearleveling_enabled, bool static_wearleveling_enabled, unsigned int static_wearleveling_threshold, int seed) :
		Sim_Object(id), address_mapping_unit(address_mapping_unit), block_manager(block_manager), tsu(tsu), flash_controller(flash_controller), force_gc(false),
		block_selection_policy(block_selection_policy), gc_age_mode(gc_age_mode), gc_d_choices(gc_d_choices),
		gc_random_seed(gc_random_seed), gc_debug_logging(gc_debug_logging), gc_threshold(gc_threshold),	use_copyback(use_copyback), 
		preemptible_gc_enabled(preemptible_gc_enabled), gc_hard_threshold(gc_hard_threshold),
		random_generator(seed), max_ongoing_gc_reqs_per_plane(max_ongoing_gc_reqs_per_plane),
		channel_count(channel_count), chip_no_per_channel(chip_no_per_channel), die_no_per_chip(die_no_per_chip), plane_no_per_die(plane_no_per_die),
		block_no_per_plane(block_no_per_plane), pages_no_per_block(page_no_per_block), sector_no_per_page(sector_no_per_page),
		dynamic_wearleveling_enabled(dynamic_wearleveling_enabled), static_wearleveling_enabled(static_wearleveling_enabled), static_wearleveling_threshold(static_wearleveling_threshold)
	{
		_my_instance = this;
		block_pool_gc_threshold = (unsigned int)(gc_threshold * (double)block_no_per_plane);
		if (block_pool_gc_threshold < 1) {
			block_pool_gc_threshold = 1;
		}
		block_pool_gc_hard_threshold = (unsigned int)(gc_hard_threshold * (double)block_no_per_plane);
		if (block_pool_gc_hard_threshold < 1) {
			block_pool_gc_hard_threshold = 1;
		}
		random_pp_threshold = (unsigned int)(rho * pages_no_per_block);
		if (block_pool_gc_threshold < max_ongoing_gc_reqs_per_plane) {
			block_pool_gc_threshold = max_ongoing_gc_reqs_per_plane;
		}
	}

	void GC_and_WL_Unit_Base::Setup_triggers()
	{
		Sim_Object::Setup_triggers();
		flash_controller->ConnectToTransactionServicedSignal(handle_transaction_serviced_signal_from_PHY);
		flash_controller->ConnectToReadExecutionStartedSignal(handle_read_execution_started);
        flash_controller->ConnectToCopybackReadCompletedSignal(handle_copyback_read_completed);
	}

	void GC_and_WL_Unit_Base::create_gc_wl_transaction(NVM::FlashMemory::Physical_Page_Address gc_wl_candidate_address, PlaneBookKeepingType* pbke){
		Block_Pool_Slot_Type* block = &pbke->Blocks[gc_wl_candidate_address.BlockID];
		
		_my_instance->tsu->Prepare_for_transaction_submit();
		NVM_Transaction_Flash_ER* gc_wl_erase_tr = new NVM_Transaction_Flash_ER(Transaction_Source_Type::GC_WL, block->Stream_id, gc_wl_candidate_address);
		std::vector<std::pair<stream_id_type, LPA_type>> cacheCommits;
		if (1 || block->Current_page_write_index - block->Invalid_page_count > 0) {
			NVM_Transaction_Flash_RD* gc_wl_read = NULL;
			NVM_Transaction_Flash_WR* gc_wl_write = NULL;
			for (flash_page_ID_type pageID = 0; pageID < block->Current_page_write_index; pageID++) {
				gc_wl_candidate_address.PageID = pageID;
				LPA_type lpa = _my_instance->flash_controller->Get_metadata(gc_wl_candidate_address.ChannelID, gc_wl_candidate_address.ChipID, gc_wl_candidate_address.DieID, gc_wl_candidate_address.PlaneID, gc_wl_candidate_address.BlockID, gc_wl_candidate_address.PageID);
				
				if (_my_instance->block_manager->Is_page_valid(block, pageID)) {
					if(block->isWL){
						Stats::Total_page_movements_for_wl++;
					}else{
						
					}
					if(block->Holds_RAID_data){
						Address_Mapping_Unit_Page_Level_And_RAID *address_mapping_unit = dynamic_cast<Address_Mapping_Unit_Page_Level_And_RAID*>(_my_instance->address_mapping_unit);
						if(_my_instance->use_copyback && !block->Is_read_refresh){
							gc_wl_write = new NVM_Transaction_Flash_WR(Transaction_Source_Type::GC_WL, address_mapping_unit->get_RAID_stream(gc_wl_candidate_address.ChannelID), _my_instance->sector_no_per_page * SECTOR_SIZE_IN_BYTE,
								NO_LPA, _my_instance->address_mapping_unit->Convert_address_to_ppa(gc_wl_candidate_address), NULL, 0, NULL, 0, INVALID_TIME_STAMP);
							gc_wl_write->ExecutionMode = WriteExecutionModeType::COPYBACK;
							_my_instance->tsu->Submit_transaction(gc_wl_write);
						}else{
							gc_wl_read = new NVM_Transaction_Flash_RD(Transaction_Source_Type::GC_WL, address_mapping_unit->get_RAID_stream(gc_wl_candidate_address.ChannelID), _my_instance->sector_no_per_page * SECTOR_SIZE_IN_BYTE,
								NO_LPA, _my_instance->address_mapping_unit->Convert_address_to_ppa(gc_wl_candidate_address), gc_wl_candidate_address, NULL, 0, NULL, 0, INVALID_TIME_STAMP);
							gc_wl_write = new NVM_Transaction_Flash_WR(Transaction_Source_Type::GC_WL, address_mapping_unit->get_RAID_stream(gc_wl_candidate_address.ChannelID), _my_instance->sector_no_per_page * SECTOR_SIZE_IN_BYTE,
								NO_LPA, NO_PPA, gc_wl_candidate_address, NULL, 0, gc_wl_read, 0, INVALID_TIME_STAMP);
							gc_wl_write->ExecutionMode = WriteExecutionModeType::SIMPLE;
							gc_wl_write->RelatedErase = gc_wl_erase_tr;
							gc_wl_read->RelatedWrite = gc_wl_write;
							
							_my_instance->tsu->Submit_transaction(gc_wl_read);//Only the read transaction would be submitted. The Write transaction is submitted when the read transaction is finished and the LPA of the target page is determined
						}
					}else if (_my_instance->use_copyback && !block->Is_read_refresh) {
						gc_wl_write = new NVM_Transaction_Flash_WR(Transaction_Source_Type::GC_WL, block->Stream_id, _my_instance->sector_no_per_page * SECTOR_SIZE_IN_BYTE,
							NO_LPA, _my_instance->address_mapping_unit->Convert_address_to_ppa(gc_wl_candidate_address), NULL, 0, NULL, 0, INVALID_TIME_STAMP);
						gc_wl_write->ExecutionMode = WriteExecutionModeType::COPYBACK;
						_my_instance->tsu->Submit_transaction(gc_wl_write);
					} else {
						
						gc_wl_read = new NVM_Transaction_Flash_RD(Transaction_Source_Type::GC_WL, block->Stream_id, _my_instance->sector_no_per_page * SECTOR_SIZE_IN_BYTE,
							NO_LPA, _my_instance->address_mapping_unit->Convert_address_to_ppa(gc_wl_candidate_address), gc_wl_candidate_address, NULL, 0, NULL, 0, INVALID_TIME_STAMP);
						gc_wl_write = new NVM_Transaction_Flash_WR(Transaction_Source_Type::GC_WL, block->Stream_id, _my_instance->sector_no_per_page * SECTOR_SIZE_IN_BYTE,
							NO_LPA, NO_PPA, gc_wl_candidate_address, NULL, 0, gc_wl_read, 0, INVALID_TIME_STAMP);
						gc_wl_write->ExecutionMode = WriteExecutionModeType::SIMPLE;
						gc_wl_write->RelatedErase = gc_wl_erase_tr;
						gc_wl_read->RelatedWrite = gc_wl_write;
						_my_instance->tsu->Submit_transaction(gc_wl_read);//Only the read transaction would be submitted. The Write transaction is submitted when the read transaction is finished and the LPA of the target page is determined
					}
					gc_wl_erase_tr->Page_movement_activities.push_back(gc_wl_write);
				}else if(_my_instance->block_manager->Is_page_Semil(block, pageID)){
					Address_Mapping_Unit_Page_Level_And_RAID *address_mapping_unit = dynamic_cast<Address_Mapping_Unit_Page_Level_And_RAID*>(_my_instance->address_mapping_unit);
					LPA_type raidLPA = address_mapping_unit->Get_And_Create_RAIDID(block->Stream_id, lpa);
					stream_id_type stream = (raidLPA & (NO_LPA << 56)) >> 56;
					raidLPA = UNIQUE_KEY_TO_LPN(stream, raidLPA);
					NVM::FlashMemory::Physical_Page_Address addr;
					cacheCommits.emplace_back(stream, raidLPA);
				}
			}
		}
		if(cacheCommits.size() > 0){
			Data_Cache_Manager_Flash_RAID *dcm = dynamic_cast<Data_Cache_Manager_Flash_RAID*>(_my_instance->address_mapping_unit->get_FTL()->Data_cache_manager);
			dcm->gc_eviction(cacheCommits, gc_wl_erase_tr);
		}
		block->Erase_transaction = gc_wl_erase_tr;
		_my_instance->tsu->Submit_transaction(gc_wl_erase_tr);
		_my_instance->tsu->Schedule();
		
	}

	void GC_and_WL_Unit_Base::gc_continue(NVM_Transaction_Flash* transaction, PlaneBookKeepingType* pbke){
		if (_my_instance->block_manager->Block_has_ongoing_gc_wl(transaction->Address)) {
			if (_my_instance->block_manager->Can_execute_gc_wl(transaction->Address)) {
				create_gc_wl_transaction(transaction->Address, pbke);
			}
		}
	}
	
    void GC_and_WL_Unit_Base::handle_copyback_read_completed(NVM_Transaction_Flash* write)
    {
        // MQSim represents the copyback read+program pair as one WRITE.
        // Account its completed read stage once, without a host completion,
        // retry, read-lock release, or maintenance re-entry on the GC source.
        auto* plane = _my_instance->block_manager->Get_plane_bookkeeping_entry(write->Address);
        auto& block = plane->Blocks[write->Address.BlockID];
        ++Stats::Total_completed_physical_read_transactions;
        if (block.Is_read_refresh) ++Stats::Internal_rr_reads;
        else ++Stats::Internal_gc_reads;
        if (write->Address.PageID + 1 == _my_instance->pages_no_per_block)
            block.dynamic_error_state.Complete_clear(block.Read_count, Device_Parameter_Set::ErrorStateModel);
        ++block.Read_count;
        if (write->Address.PageID + 1 == _my_instance->pages_no_per_block)
            block.Update_predicted_worst_fbc();
    }

	void GC_and_WL_Unit_Base::handle_read_execution_started(NVM_Transaction_Flash_RD* read, sim_time_type base_tR)
    {
        auto* plane = _my_instance->block_manager->Get_plane_bookkeeping_entry(read->Address);
        auto& block = plane->Blocks[read->Address.BlockID];
        const bool log_user_read = read->Source == Transaction_Source_Type::USERIO
            && read->UserIORequest && read->UserIORequest->Type == UserRequestType::READ
            && !read->RelatedWrite && !read->Is_active_clearing;
        const double reference_rber = Device_Parameter_Set::ReadTollReferenceBlockRBER;
        if (!block.readtoll_program_time.empty() && (reference_rber > 0 || log_user_read)) {
            const auto& addr = read->Address;
            const auto stamp = block.readtoll_program_time.at(addr.PageID);
            const auto now = Simulator->Time();
            const double age = readtoll::physical_page_age_hours(now, stamp, Device_Parameter_Set::ReadTollInitialBakeHours);
            // Imported P/E counts already include the initial wear.
            const unsigned pe = Device_Parameter_Set::ReadTollInitialBlockPE.empty()
                ? Device_Parameter_Set::ReadTollInitialPE + block.Erase_count : block.Erase_count;
            const unsigned layer = block.dynamic_error_state.page_to_wordline.at(addr.PageID);
            const double hours = std::min(18.0, age);
            const bool phased = readtoll::readonly_phased_enabled();
            sim_time_type nominal_ldpc_ns = 0;
            readtoll::ReadEstimate estimate{};
            if (reference_rber > 0) {
                estimate = readtoll::estimate_read(pe, hours, layer);

                read->readtoll_ldpc_level = estimate.level;
                nominal_ldpc_ns = 1000ULL * estimate.extra_us;
                read->readtoll_ldpc_applied_ns = nominal_ldpc_ns;
                read->readtoll_nominal_extra_us = estimate.extra_us;
                if (log_user_read) {
                    if (readtoll::ldpc_histogram_enabled()) {
                        auto& peak = read->UserIORequest->READTOLL_max_ldpc_level;
                        peak = std::max(peak, estimate.level);
                    }
                    Stats::READTOLL_fg_nominal_ldpc_ns += nominal_ldpc_ns;
                    Stats::READTOLL_fg_applied_ldpc_ns += read->readtoll_ldpc_applied_ns;
                    read->readtoll_read_age_hours = hours;
                    if (readtoll::readonly_measurement()) {
                        const unsigned tagged = block.readtoll_program_origin.empty() ? 0 : block.readtoll_program_origin.at(addr.PageID);
                        const unsigned origin = tagged || stamp == INVALID_TIME_STAMP ? tagged : 4;
                        readtoll::count_foreground_program_origin(origin, age, read->readtoll_ldpc_applied_ns);
                        if (estimate.layer_rber > readtoll::PublishedLDPCMaxRBER)
                            ++_my_instance->readtoll_passive.foreground_above_table_reads;
                    }
                } else {
                    if (phased) readtoll::count_internal_ldpc_level(estimate.level);
                    Stats::READTOLL_internal_nominal_ldpc_ns += nominal_ldpc_ns;
                    Stats::READTOLL_internal_applied_ldpc_ns += read->readtoll_ldpc_applied_ns;
                }
            }
            if (phased && log_user_read) {
                readtoll::count_readonly_foreground(layer, estimate.level, nominal_ldpc_ns, read->readtoll_ldpc_applied_ns);
            } else if (log_user_read) {
                std::ostringstream event;
                event << std::setprecision(17) << "READTOLL_READ," << now << ',' << unsigned(read->Stream_id)
                      << ',' << read->LPA << ',' << unsigned(addr.ChannelID) << ',' << unsigned(addr.ChipID)
                      << ',' << unsigned(addr.DieID) << ',' << unsigned(addr.PlaneID) << ',' << addr.BlockID
                      << ',' << addr.PageID << ',' << (block.Erase_count - block.Initial_erase_count)
                      << ',' << layer << ',' << pe << ',' << age;
                if (reference_rber > 0) {
                    event << ',' << estimate.block_rber << ',' << estimate.layer_rber << ',' << estimate.level
                          << ',' << base_tR << ',' << nominal_ldpc_ns;
                } else {
                    event << ',' << readtoll::estimate_read(pe, hours, layer).layer_rber * 10000.0;
                }
                std::cout << event.str() << '\n';
            } else if (!phased && estimate.layer_rber > readtoll::PublishedLDPCMaxRBER) {
                std::ostringstream event;
                event << std::setprecision(17) << "READTOLL_INTERNAL_LDPC_ABOVE_TABLE," << now
                      << ',' << unsigned(addr.ChannelID) << ',' << unsigned(addr.ChipID)
                      << ',' << unsigned(addr.DieID) << ',' << unsigned(addr.PlaneID)
                      << ',' << addr.BlockID << ',' << addr.PageID << ',' << pe << ',' << estimate.layer_rber;
                std::cout << event.str() << '\n';
            }
        }
        // The PHY calls this once per NAND page read before its first array pass.
        Configure_ecc_read(read, block, base_tR);
    }

	void GC_and_WL_Unit_Base::handle_transaction_serviced_signal_from_PHY(NVM_Transaction_Flash* transaction)
	{
        const bool in_replay = readtoll::readonly_measurement();
        if (in_replay && transaction->Type == Transaction_Type::READ &&
            static_cast<NVM_Transaction_Flash_RD*>(transaction)->Is_active_clearing)
            throw std::logic_error("Active clearing during a ReadToll replay");
		PlaneBookKeepingType* pbke = &(_my_instance->block_manager->plane_manager[transaction->Address.ChannelID][transaction->Address.ChipID][transaction->Address.DieID][transaction->Address.PlaneID]);
        if (transaction->Type == Transaction_Type::WRITE) {
            auto& dest = pbke->Blocks[transaction->Address.BlockID];
            dest.Record_physical_program(transaction->Address.PageID);
            _my_instance->update_retention_alarm(transaction->Address, false);
            if (in_replay) {
                unsigned origin = 4;
                if (transaction->Is_readtoll_migration) origin = 3;
                else if (transaction->Source == Transaction_Source_Type::GC_WL) {
                    const auto* erase = static_cast<NVM_Transaction_Flash_WR*>(transaction)->RelatedErase;
                    if (!erase) throw std::logic_error("Passive page copy lacks its source erase");
                    const auto& from = erase->Address;
                    origin = _my_instance->block_manager->Get_plane_bookkeeping_entry(from)->Blocks[from.BlockID].Is_read_refresh ? 2 : 1;
                    auto& counts = _my_instance->readtoll_passive;
                    if (_my_instance->block_manager->Get_plane_bookkeeping_entry(from)->Blocks[from.BlockID].READTOLL_retention_refresh)
                        ++counts.retention_rr_writes;
                    if (origin == 2) ++counts.rr_writes;
                    else ++counts.gc_writes;
                    _my_instance->block_manager->Program_transaction_serviced(transaction->Address);
                }
                if (dest.readtoll_program_origin.empty()) dest.readtoll_program_origin.resize(_my_instance->pages_no_per_block);
                dest.readtoll_program_origin.at(transaction->Address.PageID) = static_cast<uint8_t>(origin);
            }
        }
		// Count completed NAND reads, including mapping and GC reads; cache hits
		// never reach this callback. Refresh reads cannot start another refresh
		// of the source because it is already owned by GC.
		if (transaction->Type == Transaction_Type::READ) {
            auto* read = static_cast<NVM_Transaction_Flash_RD*>(transaction);
            Record_completed_ecc_read(read);
            auto& block = pbke->Blocks[transaction->Address.BlockID];
            if (read->retry_erase_generation != block.Erase_count) { PRINT_ERROR("Read completed on a reused physical block") }
            if (in_replay) {
                auto& media = _my_instance->readtoll_passive;
                ReadTollReadService* service = &media.other;
                if (read->Is_readtoll_migration) service = &media.migration;
                else if (read->Is_host_read && !read->RelatedWrite) service = &media.fg;
                else if (read->Source == Transaction_Source_Type::GC_WL) service = block.Is_read_refresh ? &media.rr : &media.gc;
                ++service->reads;
                service->passes += read->read_pass_count;
                service->nominal_ns += 1000ULL * read->readtoll_nominal_extra_us;
                service->applied_ns += read->readtoll_ldpc_applied_ns;
            }
            // The FTL learns the actual decoding result only when the page is
            // returned. UserIORequest may already have been freed by a subscriber.
            auto& policy = readtoll::migration_policy();
            if (read->readtoll_ldpc_level && read->Is_host_read && !read->RelatedWrite && !read->Is_active_clearing &&
                policy.enabled() && policy.is_hot(read->Stream_id, read->LPA)) {
                const auto stream = read->Stream_id;
                const auto lpa = read->LPA;
                const auto source = read->PPA;
                const auto layer = block.dynamic_error_state.page_to_wordline.at(read->Address.PageID);
                const auto pe = block.Erase_count + (Device_Parameter_Set::ReadTollInitialBlockPE.empty() ? Device_Parameter_Set::ReadTollInitialPE : 0);
                const auto age = read->readtoll_read_age_hours;
                const auto nominal = read->readtoll_nominal_extra_us;
                const auto applied = static_cast<unsigned>(read->readtoll_ldpc_applied_ns / 1000);
                // The PHY can release read immediately. Pass only value snapshots to the metadata engine.
                readtoll::queue_migration_observation([stream, lpa, source, layer, pe, age, nominal, applied]() {
                    PPA_type current;
                    page_status_type written;
                    auto& policy = readtoll::migration_policy();
                    if (!policy.is_hot(stream, lpa)) return;
                    _my_instance->address_mapping_unit->Get_data_mapping_info_for_gc(stream, lpa, current, written);
                    if (current != source) return;
                    policy.foreground_read(stream, lpa, current, policy.quartile(pe, age, layer), nominal, applied);
                    readtoll::request_migration_dispatch();
                });
            }
            for (unsigned int pass = 0; pass < read->read_pass_count; ++pass) {
                // Last-page physics is policy independent, including passive
                // clearing from ordinary accesses. No additional I/O is created.
                if (transaction->Address.PageID == _my_instance->pages_no_per_block - 1)
                    block.dynamic_error_state.Complete_clear(block.Read_count, Device_Parameter_Set::ErrorStateModel);
                ++block.Read_count;
            }
            if (transaction->Address.PageID + 1 == _my_instance->pages_no_per_block)
                block.Update_predicted_worst_fbc();
		}
		if (transaction->Is_readtoll_migration) {
			_my_instance->readtoll_move_completed(transaction);
			return;
		}
		switch (transaction->Source) {
			case Transaction_Source_Type::USERIO:
			case Transaction_Source_Type::MAPPING:
			case Transaction_Source_Type::CACHE:
				switch (transaction->Type)
				{
					case Transaction_Type::READ:
						_my_instance->block_manager->Read_transaction_serviced(transaction->Address);
						break;
					case Transaction_Type::WRITE:
						_my_instance->block_manager->Program_transaction_serviced(transaction->Address);
						if(_my_instance->address_mapping_unit->Is_has_writes_for_overfull_plane(transaction->Address)){
							if(!_my_instance->block_manager->Plane_has_ongoing_gc_wl(transaction->Address))
								_my_instance->Check_gc_required(1 ,transaction->Address);
						}
						break;
					default:
						PRINT_ERROR("Unexpected situation in the GC_and_WL_Unit_Base function!")
				}
				gc_continue(transaction, pbke);
				_my_instance->Check_gc_required(pbke->Get_free_block_pool_size(), transaction->Address);
				return;
			default:
				break;
		}
		if(transaction->cacheEj){
			--(*transaction->relatedCount);
			NVM_Transaction_Flash_RD * tr = (NVM_Transaction_Flash_RD*)transaction;
			if(tr->RelatedErase){
				NVM_Transaction_Flash_ER * gc_tr = (NVM_Transaction_Flash_ER*)(tr->RelatedErase);
				gc_tr->Page_movement_activities.remove(tr);
				return;
			}		

			_my_instance->block_manager->Read_transaction_serviced(transaction->Address);
			gc_continue(transaction, pbke);
			_my_instance->Check_gc_required(pbke->Get_free_block_pool_size(), transaction->Address);
			return;
		}

		switch (transaction->Type) {
			case Transaction_Type::READ:
			{
				uint64_t source_host_write_seq = _my_instance->block_manager->Get_page_host_write_seq(transaction->Address);
				PPA_type ppa;
				MPPN_type mppa;
				page_status_type page_status_bitmap;
				if(pbke->Blocks[transaction->Address.BlockID].Holds_RAID_data){
					//_my_instance->address_mapping_unit->Get_RAID_mapping_info_for_gc(transaction->Stream_id, (MVPN_type)transaction->LPA, mppa, page_status_bitmap);
					Address_Mapping_Unit_Page_Level_And_RAID *address_mapping_unit = dynamic_cast<Address_Mapping_Unit_Page_Level_And_RAID*>(_my_instance->address_mapping_unit);
					address_mapping_unit->Get_RAID_mapping_info_for_gc(transaction->Stream_id, transaction->LPA, ppa, page_status_bitmap);
					if (ppa == transaction->PPA){
						_my_instance->tsu->Prepare_for_transaction_submit();
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->write_sectors_bitmap = page_status_bitmap;
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->LPA = transaction->LPA;
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->RelatedRead = NULL;
						
						address_mapping_unit->Allocate_new_page_for_gc(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite, pbke->Blocks[transaction->Address.BlockID].Holds_mapping_data);
						_my_instance->block_manager->Set_page_host_write_seq(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->Address, source_host_write_seq);
						_my_instance->tsu->Submit_transaction(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite);
						_my_instance->tsu->Schedule();
					}else{
						PRINT_ERROR("Inconsistency found when moving a page for GC/WL!")
					}
				}else if (pbke->Blocks[transaction->Address.BlockID].Holds_mapping_data) {
					
					_my_instance->address_mapping_unit->Get_translation_mapping_info_for_gc(transaction->Stream_id, (MVPN_type)transaction->LPA, mppa, page_status_bitmap);
					//There has been no write on the page since GC start, and it is still valid
					if (mppa == transaction->PPA) {
						_my_instance->tsu->Prepare_for_transaction_submit();
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->write_sectors_bitmap = FULL_PROGRAMMED_PAGE;
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->LPA = transaction->LPA;
						
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->RelatedRead = NULL;
						_my_instance->address_mapping_unit->Allocate_new_page_for_gc(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite, pbke->Blocks[transaction->Address.BlockID].Holds_mapping_data);
						_my_instance->block_manager->Set_page_host_write_seq(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->Address, source_host_write_seq);
						_my_instance->tsu->Submit_transaction(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite);
						_my_instance->tsu->Schedule();
					} else {
						PRINT_ERROR("Inconsistency found when moving a page for GC/WL!")
					}
				} else {
					_my_instance->address_mapping_unit->Get_data_mapping_info_for_gc(transaction->Stream_id, transaction->LPA, ppa, page_status_bitmap);
					Address_Mapping_Unit_Page_Level_And_RAID *address_mapping_unit = dynamic_cast<Address_Mapping_Unit_Page_Level_And_RAID*>(_my_instance->address_mapping_unit);
					address_mapping_unit = NULL;
					if(address_mapping_unit){
						ppa = address_mapping_unit->Get_ppa(true, transaction->Stream_id, transaction->LPA);
						page_status_bitmap = address_mapping_unit->Get_page_status(true, transaction->Stream_id, transaction->LPA);
						
					}
					//There has been no write on the page since GC start, and it is still valid
					if (ppa == transaction->PPA) {
						_my_instance->tsu->Prepare_for_transaction_submit();
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->write_sectors_bitmap = page_status_bitmap;
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->LPA = transaction->LPA;
						((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->RelatedRead = NULL;
						_my_instance->address_mapping_unit->Allocate_new_page_for_gc(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite, pbke->Blocks[transaction->Address.BlockID].Holds_mapping_data);
						_my_instance->block_manager->Set_page_host_write_seq(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->Address, source_host_write_seq);
						_my_instance->tsu->Submit_transaction(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite);
						_my_instance->tsu->Schedule();
					} else {
						PRINT_ERROR("Inconsistency found when moving a page for GC/WL!")
					}

				}
				if(((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite){
					((NVM_Transaction_Flash_RD*)transaction)->RelatedWrite->RelatedRead = NULL;
				}
				break;
			}
			case Transaction_Type::WRITE:
				if (pbke->Blocks[((NVM_Transaction_Flash_WR*)transaction)->RelatedErase->Address.BlockID].Is_read_refresh) {
					++Stats::Total_page_movements_for_read_refresh;
				} else {
					++Stats::Total_page_movements_for_gc;
				}
				if(pbke->Blocks[((NVM_Transaction_Flash_WR*)transaction)->RelatedErase->Address.BlockID].Holds_RAID_data){
					auto *address_mapping_unit = dynamic_cast<Address_Mapping_Unit_Page_Level_And_RAID*>(_my_instance->address_mapping_unit);
					stream_id_type streamId = address_mapping_unit->get_RAID_stream(((NVM_Transaction_Flash_WR*)transaction)->RelatedErase->Address.ChannelID);
					address_mapping_unit->Remove_barrier_for_accessing_RAID(streamId, transaction->LPA);
				}else if (pbke->Blocks[((NVM_Transaction_Flash_WR*)transaction)->RelatedErase->Address.BlockID].Holds_mapping_data) {
					_my_instance->address_mapping_unit->Remove_barrier_for_accessing_mvpn(transaction->Stream_id, (MVPN_type)transaction->LPA);
					DEBUG(Simulator->Time() << ": MVPN=" << (MVPN_type)transaction->LPA << " unlocked!!");
					
				} else {
					_my_instance->address_mapping_unit->Remove_barrier_for_accessing_lpa(transaction->Stream_id, transaction->LPA);
					DEBUG(Simulator->Time() << ": LPA=" << (MVPN_type)transaction->LPA << " unlocked!!");
				}
				pbke->Blocks[((NVM_Transaction_Flash_WR*)transaction)->RelatedErase->Address.BlockID].Erase_transaction->Page_movement_activities.remove((NVM_Transaction_Flash_WR*)transaction);
				break;
			case Transaction_Type::ERASE:
				if (in_replay) {
					if (pbke->Blocks[transaction->Address.BlockID].READTOLL_retention_refresh) ++_my_instance->readtoll_passive.retention_rr_erases;
					if (pbke->Blocks[transaction->Address.BlockID].Is_read_refresh) ++_my_instance->readtoll_passive.rr_erases;
					else ++_my_instance->readtoll_passive.gc_erases;
				}
				if (in_replay) {
					const auto& victim = pbke->Blocks[transaction->Address.BlockID];
					if (victim.READTOLL_migration_pins || victim.Ongoing_user_program_count || victim.Ongoing_user_read_count ||
						victim.Invalid_page_count != victim.Current_page_write_index)
						throw std::logic_error("ReadToll passive erase completed with outstanding pages or media operations");
				}
				if (!pbke->Ongoing_erase_operations.erase(transaction->Address.BlockID))
					throw std::logic_error("Completed erase had no registered victim");
				if (pbke->Blocks[transaction->Address.BlockID].Is_read_refresh) {
					++Stats::Total_read_refresh_completions;
				}
				_my_instance->block_manager->Add_erased_block_to_pool(transaction->Address);
					_my_instance->update_retention_alarm(transaction->Address, true);
				_my_instance->block_manager->GC_WL_finished(transaction->Address);
				_my_instance->address_mapping_unit->Start_servicing_writes_for_overfull_plane(transaction->Address);//Must be inovked after above statements since it may lead to flash page consumption for waiting program transactions
				
				if (_my_instance->check_static_wl_required(transaction->Address)) {
					_my_instance->run_static_wearleveling(transaction->Address);
				}
				if (_my_instance->Stop_servicing_writes_inter(transaction->Address)) {
					_my_instance->Check_gc_required(pbke->Get_free_block_pool_size(), transaction->Address);
				}
				break;
			default:
				break;
		}
		// Retry any deferred block once an erase releases plane resources.
		// Reads/programs check only their own block; no per-read plane scan.
		if (!in_replay && transaction->Type == Transaction_Type::ERASE) {
			for (flash_block_ID_type id = 0; id < _my_instance->block_no_per_plane; ++id) {
				const auto& block = pbke->Blocks[id];
				if (block.Read_refresh_threshold != 0 && block.Read_count >= block.Read_refresh_threshold
					&& !block.Has_ongoing_gc_wl && block.Ongoing_user_program_count == 0
					&& block.Current_page_write_index != 0) {
					auto pending = transaction->Address;
					pending.BlockID = id;
					_my_instance->Check_gc_required(pbke->Get_free_block_pool_size(), pending);
					break;
				}
			}
		}
		_my_instance->Check_gc_required(pbke->Get_free_block_pool_size(), transaction->Address);
		//gc_continue(transaction, pbke);
		wake_retention();
		if (in_replay && transaction->Type == Transaction_Type::ERASE && readtoll::migration_policy().enabled()) {
			// Passive copies can advance the same frontier that deferred a candidate.
			readtoll::migration_policy().frontiers_changed();
			readtoll::request_migration_dispatch();
		}
	}

	void GC_and_WL_Unit_Base::Start_simulation()
	{
		auto& policy = readtoll::migration_policy();
		if (policy.enabled()) {
			policy.set_resolver([this](unsigned stream, uint64_t lpa, readtoll::MigrationLocation& out) {
				return readtoll_resolve(stream, lpa, out);
			});
		}
	}

	void GC_and_WL_Unit_Base::Validate_simulation_config()
	{
		if (use_copyback || Device_Parameter_Set::ReadTollReferenceBlockRBER <= 0)
			throw std::invalid_argument("ReadToll needs explicit NAND page copies and a positive LDPC calibration");
	}

	void GC_and_WL_Unit_Base::Execute_simulator_event(MQSimEngine::Sim_Event* ev)
	{
        dispatch_retention(ev);
	}

	GC_Block_Selection_Policy_Type GC_and_WL_Unit_Base::Get_gc_policy()
	{
		return block_selection_policy;
	}

	unsigned int GC_and_WL_Unit_Base::Get_GC_policy_specific_parameter()
	{
		switch (block_selection_policy) {
			case GC_Block_Selection_Policy_Type::RGA:
			case GC_Block_Selection_Policy_Type::D_CHOICE:
				return rga_set_size;
			case GC_Block_Selection_Policy_Type::D_CHOICE_GREEDY:
			case GC_Block_Selection_Policy_Type::D_CHOICE_COST_BENEFIT:
				return gc_d_choices;
			case GC_Block_Selection_Policy_Type::RANDOM_PP:
				return random_pp_threshold;
			default:
				break;
		}

		return 0;
	}

	unsigned int GC_and_WL_Unit_Base::Get_minimum_number_of_free_pages_before_GC()
	{
		return block_pool_gc_threshold;
		/*if (preemptible_gc_enabled)
			return block_pool_gc_hard_threshold;
		else return block_pool_gc_threshold;*/
	}

	bool GC_and_WL_Unit_Base::Use_dynamic_wearleveling()
	{
		return dynamic_wearleveling_enabled;
	}

	inline bool GC_and_WL_Unit_Base::Use_static_wearleveling()
	{
		return static_wearleveling_enabled;
	}

	bool GC_and_WL_Unit_Base::Stop_servicing_writes_inter(const NVM::FlashMemory::Physical_Page_Address& plane_address){
		PlaneBookKeepingType* pbke = &(_my_instance->block_manager->plane_manager[plane_address.ChannelID][plane_address.ChipID][plane_address.DieID][plane_address.PlaneID]);
		if(block_manager->Get_pool_size(plane_address) >= max_ongoing_gc_reqs_per_plane){
			return false;
		}else{
			for(int i = 0; i < block_no_per_plane; ++i){
				if(pbke->Blocks[i].Has_ongoing_gc_wl){
					return false;
				}
			}
			return true;
		}
	}
	
	bool GC_and_WL_Unit_Base::Stop_servicing_writes(const NVM::FlashMemory::Physical_Page_Address& plane_address)
	{
		PlaneBookKeepingType* pbke = &(_my_instance->block_manager->plane_manager[plane_address.ChannelID][plane_address.ChipID][plane_address.DieID][plane_address.PlaneID]);
		if(block_manager->Get_pool_size(plane_address) > max_ongoing_gc_reqs_per_plane){
			return false;
		}else{
			for(int i = 0; i < block_no_per_plane; ++i){
				if(pbke->Blocks[i].Has_ongoing_gc_wl){
					return true;
				}
				if(pbke->Blocks[i].Ongoing_user_program_count){
					return true;
				}
			}
				
			return false;
		}
	}

	bool GC_and_WL_Unit_Base::is_safe_gc_wl_candidate(const PlaneBookKeepingType* plane_record, const flash_block_ID_type gc_wl_candidate_block_id)
	{
		//The block shouldn't be a current write frontier
		for (unsigned int stream_id = 0; stream_id < address_mapping_unit->Get_no_of_input_streams(); stream_id++) {
			if ((&plane_record->Blocks[gc_wl_candidate_block_id]) == plane_record->Data_wf[stream_id]
				|| (&plane_record->Blocks[gc_wl_candidate_block_id]) == plane_record->Translation_wf[stream_id]
				|| (&plane_record->Blocks[gc_wl_candidate_block_id]) == plane_record->GC_wf[stream_id]) {
				return false;
			}
		}

		//The block shouldn't have an ongoing program request (all pages must already be written)
		if (plane_record->Blocks[gc_wl_candidate_block_id].Ongoing_user_program_count > 0 ||
			plane_record->Blocks[gc_wl_candidate_block_id].READTOLL_migration_pins) {
			return false;
		}

		if (plane_record->Blocks[gc_wl_candidate_block_id].Has_ongoing_gc_wl) {
			return false;
		}

		return true;
	}

	inline bool GC_and_WL_Unit_Base::check_static_wl_required(const NVM::FlashMemory::Physical_Page_Address plane_address)
	{
		return static_wearleveling_enabled && !readtoll::readonly_measurement() &&
			(block_manager->Get_min_max_erase_difference(plane_address) >= static_wearleveling_threshold);
	}

	void GC_and_WL_Unit_Base::run_static_wearleveling(const NVM::FlashMemory::Physical_Page_Address plane_address)
	{
		PlaneBookKeepingType* pbke = block_manager->Get_plane_bookkeeping_entry(plane_address);
		flash_block_ID_type wl_candidate_block_id = block_manager->Get_coldest_block_id(plane_address);
		if (!is_safe_gc_wl_candidate(pbke, wl_candidate_block_id) 
		|| pbke->Ongoing_erase_operations.find(wl_candidate_block_id) != pbke->Ongoing_erase_operations.end()
		|| pbke->Blocks[wl_candidate_block_id].Current_page_write_index != pages_no_per_block) {
			return;
		}

		NVM::FlashMemory::Physical_Page_Address wl_candidate_address(plane_address);
		wl_candidate_address.BlockID = wl_candidate_block_id;

		//Run the state machine to protect against race condition
		block_manager->GC_WL_started(wl_candidate_address);
		
		pbke->Ongoing_erase_operations.insert(wl_candidate_block_id);
		address_mapping_unit->Set_barrier_for_accessing_physical_block(wl_candidate_address);//Lock the block, so no user request can intervene while the GC is progressing
		Stats::Total_wl_executions++;

		pbke->Blocks[wl_candidate_address.BlockID].isWL = true;
		if (block_manager->Can_execute_gc_wl(wl_candidate_address)) {//If there are ongoing requests targeting the candidate block, the gc execution should be postponed
			create_gc_wl_transaction(wl_candidate_address, pbke);
		}
	}
}
