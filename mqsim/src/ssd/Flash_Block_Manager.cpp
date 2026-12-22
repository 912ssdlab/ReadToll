
#include "../nvm_chip/flash_memory/Physical_Page_Address.h"
#include "Flash_Block_Manager.h"
#include "Stats.h"
#include "../exec/Device_Parameter_Set.h"
#include <algorithm>
#include <random>
#include <stdexcept>
#include "InitialMappingAudit.h"

namespace SSD_Components
{
	Flash_Block_Manager::Flash_Block_Manager(GC_and_WL_Unit_Base* gc_and_wl_unit, unsigned int max_allowed_block_erase_count, unsigned int total_concurrent_streams_no,
		unsigned int channel_count, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die,
		unsigned int block_no_per_plane, unsigned int page_no_per_block)
		: Flash_Block_Manager_Base(gc_and_wl_unit, max_allowed_block_erase_count, total_concurrent_streams_no, channel_count, chip_no_per_channel, die_no_per_chip,
			plane_no_per_die, block_no_per_plane, page_no_per_block)
	{
	}

	Flash_Block_Manager::~Flash_Block_Manager()
	{
	}

	void Flash_Block_Manager::Allocate_block_and_page_in_plane_for_user_write(const stream_id_type stream_id, NVM::FlashMemory::Physical_Page_Address& page_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Valid_pages_count++;
		plane_record->Free_pages_count--;	
		
		if(plane_record->Data_wf[stream_id] == NULL){
			plane_record->Data_wf[stream_id] = plane_record->Get_a_free_block(stream_id, false);
			Record_block_allocation(plane_record->Data_wf[stream_id]);
			gc_and_wl_unit->Check_gc_required(plane_record->Get_free_block_pool_size(), page_address);
		}	

		Block_Pool_Slot_Type* written_block = plane_record->Data_wf[stream_id];
		page_address.BlockID = written_block->BlockID;
		page_address.PageID = written_block->Current_page_write_index++;
		Record_host_page_write(written_block, page_address.PageID);
		written_block->Last_write_time = Simulator->Time();
		program_transaction_issued(page_address);

		//The current write frontier block is written to the end
		if(written_block->Current_page_write_index == pages_no_per_block) {
			Record_block_close(written_block);
			//Assign a new write frontier block
			plane_record->Data_wf[stream_id] = plane_record->Get_a_free_block(stream_id, false);
			Record_block_allocation(plane_record->Data_wf[stream_id]);
			gc_and_wl_unit->Check_gc_required(plane_record->Get_free_block_pool_size(), page_address);
		}

		plane_record->Check_bookkeeping_correctness(page_address);
	}

	void Flash_Block_Manager::Allocate_block_and_page_in_plane_for_gc_write(const stream_id_type stream_id, NVM::FlashMemory::Physical_Page_Address& page_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Valid_pages_count++;
		plane_record->Free_pages_count--;	

		if(plane_record->GC_wf[stream_id] == NULL){
			plane_record->GC_wf[stream_id] = plane_record->Get_a_free_block(stream_id, false);
			Record_block_allocation(plane_record->GC_wf[stream_id]);
			//gc_and_wl_unit->Check_gc_required(plane_record->Get_free_block_pool_size(), page_address);
		}

		Block_Pool_Slot_Type* written_block = plane_record->GC_wf[stream_id];
		page_address.BlockID = written_block->BlockID;
		page_address.PageID = written_block->Current_page_write_index++;
		Record_non_host_page_write(written_block, page_address.PageID);
		written_block->Last_write_time = Simulator->Time();
		
		//The current write frontier block is written to the end
		if (written_block->Current_page_write_index == pages_no_per_block) {
			Record_block_close(written_block);
			//Assign a new write frontier block
			plane_record->GC_wf[stream_id] = plane_record->Get_a_free_block(stream_id, false);
			Record_block_allocation(plane_record->GC_wf[stream_id]);
			//gc_and_wl_unit->Check_gc_required(plane_record->Get_free_block_pool_size(), page_address);
		}
		plane_record->Check_bookkeeping_correctness(page_address);
	}
	
	void Flash_Block_Manager::Allocate_Pages_in_block_and_invalidate_remaining_for_preconditioning(const stream_id_type stream_id, const NVM::FlashMemory::Physical_Page_Address& plane_address, std::vector<NVM::FlashMemory::Physical_Page_Address>& page_addresses)
	{
		if(page_addresses.size() > pages_no_per_block) {
			PRINT_ERROR("Error while precondition a physical block: the size of the address list is larger than the pages_no_per_block!")
		}
			
		PlaneBookKeepingType *plane_record = &plane_manager[plane_address.ChannelID][plane_address.ChipID][plane_address.DieID][plane_address.PlaneID];
		if (plane_record->Data_wf[stream_id] != NULL && plane_record->Data_wf[stream_id]->Current_page_write_index > 0) {
			PRINT_ERROR("Illegal operation: the Allocate_Pages_in_block_and_invalidate_remaining_for_preconditioning function should be executed for an erased block!")
		}

		if(plane_record->Data_wf[stream_id] == NULL){
			plane_record->Data_wf[stream_id] = plane_record->Get_a_free_block(stream_id, false);
			Record_block_allocation(plane_record->Data_wf[stream_id]);
		}

		// Only the initial valid mask varies. Program in ascending physical order
		// and assign the existing LPA sequence to the selected slots in that order.
		const auto& layout = readtoll::prefill_layout();
		auto* block = plane_record->Data_wf[stream_id];
		NVM::FlashMemory::Physical_Page_Address addr(plane_address);
		addr.BlockID = block->BlockID;
		std::mt19937_64 positions;
		if (layout.randomized) {
			// An independent deterministic stream per physical block avoids
			// consuming random draws from the workload or media model.
			std::seed_seq seed{uint32_t(layout.seed), uint32_t(layout.seed >> 32),
				uint32_t(addr.ChannelID), uint32_t(addr.ChipID), uint32_t(addr.DieID),
				uint32_t(addr.PlaneID), uint32_t(addr.BlockID)};
			positions.seed(seed);
		}
		size_t assigned = 0;
		while (block->Current_page_write_index < pages_no_per_block) {
			const uint64_t slots = pages_no_per_block - block->Current_page_write_index;
			const uint64_t needed = page_addresses.size() - assigned;
			bool live = needed != 0;
			if (layout.randomized && needed && needed < slots) {
				// Select with probability needed / slots without replacement.
				// Rejection removes bias from reducing 64-bit draws modulo slots.
				const uint64_t reject = (uint64_t(0) - slots) % slots;
				uint64_t draw;
				do { draw = positions(); } while (draw < reject);
				live = draw % slots < needed;
			}
			addr.PageID = block->Current_page_write_index++;
			--plane_record->Free_pages_count;
			Record_non_host_page_write(block, addr.PageID);
			if (live) {
				++plane_record->Valid_pages_count;
				page_addresses[assigned].BlockID = addr.BlockID;
				page_addresses[assigned++].PageID = addr.PageID;
				block->Last_write_time = Simulator->Time();
			} else {
				Invalidate_page_in_block_for_preconditioning(stream_id, addr);
			}
			plane_record->Check_bookkeeping_correctness(addr);
		}
		if (assigned != page_addresses.size())
			throw std::logic_error("Preconditioning lost a valid page");

		//Update the write frontier
		Record_block_close(plane_record->Data_wf[stream_id]);
		plane_record->Data_wf[stream_id] = plane_record->Get_a_free_block(stream_id, false);
		Record_block_allocation(plane_record->Data_wf[stream_id]);
	}

	void Flash_Block_Manager::Allocate_block_and_page_in_plane_for_translation_write(const stream_id_type streamID, NVM::FlashMemory::Physical_Page_Address& page_address, bool is_for_gc)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Valid_pages_count++;
		plane_record->Free_pages_count--;

		if(plane_record->Translation_wf[streamID] == NULL){
			plane_record->Translation_wf[streamID] = plane_record->Get_a_free_block(streamID, true);
			Record_block_allocation(plane_record->Translation_wf[streamID]);
			if (!is_for_gc) {
				gc_and_wl_unit->Check_gc_required(plane_record->Get_free_block_pool_size(), page_address);
			}
		}

		Block_Pool_Slot_Type* written_block = plane_record->Translation_wf[streamID];
		page_address.BlockID = written_block->BlockID;
		page_address.PageID = written_block->Current_page_write_index++;
		Record_non_host_page_write(written_block, page_address.PageID);
		written_block->Last_write_time = Simulator->Time();
		if(!is_for_gc)
			program_transaction_issued(page_address);

		//The current write frontier block for translation pages is written to the end
		if (written_block->Current_page_write_index == pages_no_per_block) {
			Record_block_close(written_block);
			//Assign a new write frontier block
			plane_record->Translation_wf[streamID] = plane_record->Get_a_free_block(streamID, true);
			Record_block_allocation(plane_record->Translation_wf[streamID]);
			if (!is_for_gc) {
				gc_and_wl_unit->Check_gc_required(plane_record->Get_free_block_pool_size(), page_address);
			}
		}
		plane_record->Check_bookkeeping_correctness(page_address);
	}

	void Flash_Block_Manager::Allocate_block_and_page_in_plane_for_RAID_write(const stream_id_type streamID, NVM::FlashMemory::Physical_Page_Address& page_address, bool is_for_gc)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Valid_pages_count++;
		plane_record->Free_pages_count--;

		if(plane_record->Raid_wf == NULL){
			plane_record->Raid_wf = plane_record->Get_a_free_block(streamID, false);
			Record_block_allocation(plane_record->Raid_wf);
			plane_record->Raid_wf->Holds_RAID_data = true;
			if (!is_for_gc) {
				gc_and_wl_unit->Check_gc_required(plane_record->Get_free_block_pool_size(), page_address);
			}
		}

		Block_Pool_Slot_Type* written_block = plane_record->Raid_wf;
		page_address.BlockID = written_block->BlockID;
		page_address.PageID = written_block->Current_page_write_index++;
		if (is_for_gc) {
			Record_non_host_page_write(written_block, page_address.PageID);
		} else {
			Record_host_page_write(written_block, page_address.PageID);
		}
		written_block->Last_write_time = Simulator->Time();
		if(!is_for_gc)
			program_transaction_issued(page_address);

		//The current write frontier block for translation pages is written to the end
		if (written_block->Current_page_write_index == pages_no_per_block) {
			Record_block_close(written_block);
			//Assign a new write frontier block
			plane_record->Raid_wf = plane_record->Get_a_free_block(streamID, false);
			Record_block_allocation(plane_record->Raid_wf);
			plane_record->Raid_wf->Holds_RAID_data = true;
			if (!is_for_gc) {
				gc_and_wl_unit->Check_gc_required(plane_record->Get_free_block_pool_size(), page_address);
			}
		}
		plane_record->Check_bookkeeping_correctness(page_address);
	}


	inline void Flash_Block_Manager::Invalidate_page_in_block(const stream_id_type stream_id, const NVM::FlashMemory::Physical_Page_Address& page_address)
	{
		PlaneBookKeepingType* plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Invalid_pages_count++;
		plane_record->Valid_pages_count--;
		
		if (!plane_record->Blocks[page_address.BlockID].Holds_RAID_data && plane_record->Blocks[page_address.BlockID].Stream_id != stream_id) {
			
			PRINT_ERROR("Inconsistent status in the Invalidate_page_in_block function! The accessed block is not allocated to stream " << stream_id <<" " <<plane_record->Blocks[page_address.BlockID].Stream_id)
		}
		
		plane_record->Blocks[page_address.BlockID].Invalid_page_count++;
		plane_record->Blocks[page_address.BlockID].Invalid_page_bitmap[page_address.PageID / 64] |= ((uint64_t)0x1) << (page_address.PageID % 64);
		plane_record->Blocks[page_address.BlockID].dynamic_error_state.Invalidate(page_address.PageID, Device_Parameter_Set::ErrorStateModel);
		plane_record->Blocks[page_address.BlockID].Last_invalidation_seq = global_host_page_write_seq;
		gc_and_wl_unit->Notify_page_invalidation(page_address,
			plane_record->Blocks[page_address.BlockID].Current_page_write_index
			- plane_record->Blocks[page_address.BlockID].Invalid_page_count);
	}

	inline void Flash_Block_Manager::Invalidate_page_in_block_for_preconditioning(const stream_id_type stream_id, const NVM::FlashMemory::Physical_Page_Address& page_address)
	{
		PlaneBookKeepingType* plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Invalid_pages_count++;
		if (plane_record->Blocks[page_address.BlockID].Stream_id != stream_id) {
			PRINT_ERROR("Inconsistent status in the Invalidate_page_in_block function! The accessed block is not allocated to stream " << stream_id)
		}
		plane_record->Blocks[page_address.BlockID].Invalid_page_count++;
		plane_record->Blocks[page_address.BlockID].Invalid_page_bitmap[page_address.PageID / 64] |= ((uint64_t)0x1) << (page_address.PageID % 64);
		plane_record->Blocks[page_address.BlockID].dynamic_error_state.Invalidate(page_address.PageID, Device_Parameter_Set::ErrorStateModel);
		plane_record->Blocks[page_address.BlockID].Last_invalidation_seq = global_host_page_write_seq;
		gc_and_wl_unit->Notify_page_invalidation(page_address,
			plane_record->Blocks[page_address.BlockID].Current_page_write_index
			- plane_record->Blocks[page_address.BlockID].Invalid_page_count);
	}

	void Flash_Block_Manager::Add_erased_block_to_pool(const NVM::FlashMemory::Physical_Page_Address& block_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[block_address.ChannelID][block_address.ChipID][block_address.DieID][block_address.PlaneID];
		Block_Pool_Slot_Type* block = &(plane_record->Blocks[block_address.BlockID]);
		plane_record->Free_pages_count += block->Invalid_page_count;
		plane_record->Invalid_pages_count -= block->Invalid_page_count;

		auto* histogram = Stats::Block_erase_histogram[block_address.ChannelID][block_address.ChipID][block_address.DieID][block_address.PlaneID];
		--histogram[std::min(block->Erase_count, max_allowed_block_erase_count)];
		gc_and_wl_unit->Notify_block_erased(block_address);
		block->Erase();
		++histogram[std::min(block->Erase_count, max_allowed_block_erase_count)];
		plane_record->Add_to_free_block_pool(block, gc_and_wl_unit->Use_dynamic_wearleveling());
		plane_record->Check_bookkeeping_correctness(block_address);
	}

	inline unsigned int Flash_Block_Manager::Get_pool_size(const NVM::FlashMemory::Physical_Page_Address& plane_address)
	{
		return (unsigned int) plane_manager[plane_address.ChannelID][plane_address.ChipID][plane_address.DieID][plane_address.PlaneID].Free_block_pool.size();
	}
}
