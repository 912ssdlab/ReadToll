#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <set>
#include <string>
#include <vector>
#include "GC_and_WL_Unit_Page_Level.h"
#include "Flash_Block_Manager.h"
#include "FTL.h"
#include "Stats.h"
#include "ReplayPhase.h"
#include "../exec/Flash_Parameter_Set.h"
#include "../exec/Device_Parameter_Set.h"

namespace SSD_Components
{
	GC_and_WL_Unit_Page_Level::GC_and_WL_Unit_Page_Level(const sim_object_id_type& id,
		Address_Mapping_Unit_Base* address_mapping_unit, Flash_Block_Manager_Base* block_manager, TSU_Base* tsu, NVM_PHY_ONFI* flash_controller,
		GC_Block_Selection_Policy_Type block_selection_policy, GC_Age_Mode_Type gc_age_mode,
		unsigned int gc_d_choices, unsigned int gc_random_seed, bool gc_debug_logging,
		double gc_threshold, bool preemptible_gc_enabled, double gc_hard_threshold,
		unsigned int channel_count, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die,
		unsigned int block_no_per_plane, unsigned int page_no_per_block, unsigned int sectors_per_page,
		bool use_copyback, double rho, unsigned int max_ongoing_gc_reqs_per_plane, bool dynamic_wearleveling_enabled,
		bool static_wearleveling_enabled, unsigned int static_wearleveling_threshold, int seed)
		: GC_and_WL_Unit_Base(id, address_mapping_unit, block_manager, tsu, flash_controller,
			block_selection_policy, gc_age_mode, gc_d_choices, gc_random_seed, gc_debug_logging,
			gc_threshold, preemptible_gc_enabled, gc_hard_threshold,
			channel_count, chip_no_per_channel, die_no_per_chip, plane_no_per_die, block_no_per_plane,
			page_no_per_block, sectors_per_page, use_copyback, rho, max_ongoing_gc_reqs_per_plane,
			dynamic_wearleveling_enabled, static_wearleveling_enabled, static_wearleveling_threshold, seed),
        gc_random_engine(gc_random_seed), gc_event_number(0)
	{
		rga_set_size = (unsigned int)log2(block_no_per_plane);
		if (rga_set_size == 0) {
			rga_set_size = 1;
		}
		size_t plane_count = (size_t)channel_count * chip_no_per_channel * die_no_per_chip * plane_no_per_die;
		ccb_buckets.resize(plane_count);
		for (size_t plane = 0; plane < plane_count; plane++) ccb_buckets[plane].resize(page_no_per_block + 1);
		ccb_bucket_by_block.assign(plane_count * block_no_per_plane, -1);
		ccb_position_by_block.resize(plane_count * block_no_per_plane);
	}

	size_t GC_and_WL_Unit_Page_Level::Get_ccb_state_index(size_t plane_index, flash_block_ID_type block_id) const
	{
		return plane_index * block_no_per_plane + block_id;
	}

	void GC_and_WL_Unit_Page_Level::Notify_page_invalidation(
		const NVM::FlashMemory::Physical_Page_Address& page_address, unsigned int valid_pages_after)
	{
		if (block_selection_policy != GC_Block_Selection_Policy_Type::CCB) return;
		size_t plane_index = Get_plane_index(page_address);
		size_t state_index = Get_ccb_state_index(plane_index, page_address.BlockID);
		int old_bucket = ccb_bucket_by_block[state_index];
		if (old_bucket >= 0) ccb_buckets[plane_index][(size_t)old_bucket].erase(ccb_position_by_block[state_index]);
		if (valid_pages_after > pages_no_per_block) valid_pages_after = pages_no_per_block;
		auto& bucket = ccb_buckets[plane_index][valid_pages_after];
		bucket.push_back(page_address.BlockID);
		ccb_position_by_block[state_index] = --bucket.end();
		ccb_bucket_by_block[state_index] = (int)valid_pages_after;
	}

	void GC_and_WL_Unit_Page_Level::Notify_block_erased(
		const NVM::FlashMemory::Physical_Page_Address& block_address)
	{
		if (block_selection_policy != GC_Block_Selection_Policy_Type::CCB) return;
		size_t plane_index = Get_plane_index(block_address);
		size_t state_index = Get_ccb_state_index(plane_index, block_address.BlockID);
		int bucket_id = ccb_bucket_by_block[state_index];
		if (bucket_id >= 0) {
			ccb_buckets[plane_index][(size_t)bucket_id].erase(ccb_position_by_block[state_index]);
			ccb_bucket_by_block[state_index] = -1;
		}
	}

	size_t GC_and_WL_Unit_Page_Level::Get_plane_index(const NVM::FlashMemory::Physical_Page_Address& a) const
	{
		return (((size_t)a.ChannelID * chip_no_per_channel + a.ChipID) * die_no_per_chip + a.DieID)
			* plane_no_per_die + a.PlaneID;
	}

	bool GC_and_WL_Unit_Page_Level::GC_is_in_urgent_mode(const NVM::FlashMemory::Flash_Chip* chip)
	{
		if (!preemptible_gc_enabled) {
			return true;
		}

		NVM::FlashMemory::Physical_Page_Address addr;
		addr.ChannelID = chip->ChannelID;
		addr.ChipID = chip->ChipID;
		for (unsigned int die_id = 0; die_id < die_no_per_chip; die_id++) {
			for (unsigned int plane_id = 0; plane_id < plane_no_per_die; plane_id++) {
				addr.DieID = die_id;
				addr.PlaneID = plane_id;
				if (block_manager->Get_pool_size(addr) < block_pool_gc_hard_threshold) {
					return true;
				}
			}
		}

		return false;
	}

	std::vector<flash_block_ID_type> GC_and_WL_Unit_Page_Level::Get_eligible_victim_blocks(PlaneBookKeepingType* pbke)
	{
		std::vector<flash_block_ID_type> eligible;
		for (flash_block_ID_type block_id = 0; block_id < block_no_per_plane; block_id++) {
			Block_Pool_Slot_Type* block = &pbke->Blocks[block_id];
			if (block->Current_page_write_index != pages_no_per_block
				|| block->Invalid_page_count == 0
				|| pbke->Ongoing_erase_operations.find(block_id) != pbke->Ongoing_erase_operations.end()
				|| block->Has_ongoing_gc_wl
				|| !is_safe_gc_wl_candidate(pbke, block_id)) {
				continue;
			}
			eligible.push_back(block_id);
		}
		return eligible;
	}

	bool GC_and_WL_Unit_Page_Level::Is_eligible_victim_block(PlaneBookKeepingType* pbke,
		flash_block_ID_type block_id) const
	{
		Block_Pool_Slot_Type* block = &pbke->Blocks[block_id];
		return block->Current_page_write_index == pages_no_per_block && block->Invalid_page_count > 0
			&& pbke->Ongoing_erase_operations.find(block_id) == pbke->Ongoing_erase_operations.end()
			&& !block->Has_ongoing_gc_wl
			&& const_cast<GC_and_WL_Unit_Page_Level*>(this)->is_safe_gc_wl_candidate(pbke, block_id);
	}

	unsigned long long GC_and_WL_Unit_Page_Level::Get_block_age(PlaneBookKeepingType* pbke, flash_block_ID_type block_id)
	{
		Block_Pool_Slot_Type* block = &pbke->Blocks[block_id];
		uint64_t current_seq = block_manager->Get_global_host_page_write_seq();
		uint64_t reference_seq = 0;

		switch (gc_age_mode) {
			case GC_Age_Mode_Type::ALLOCATION:
				reference_seq = block->Allocation_seq;
				break;
			case GC_Age_Mode_Type::CLOSE:
				reference_seq = block->Close_seq;
				break;
			case GC_Age_Mode_Type::YOUNGEST_VALID:
			{
				uint64_t youngest_valid_seq = 0;
				for (flash_page_ID_type page_id = 0; page_id < block->Current_page_write_index; page_id++) {
					if (block_manager->Is_page_valid(block, page_id)
						&& block->Page_host_write_seq[page_id] > youngest_valid_seq) {
						youngest_valid_seq = block->Page_host_write_seq[page_id];
					}
				}
				reference_seq = youngest_valid_seq;
				break;
			}
			case GC_Age_Mode_Type::LAST_INVALIDATION:
				reference_seq = block->Last_invalidation_seq;
				break;
		}

		return current_seq >= reference_seq ? current_seq - reference_seq : 0;
	}

	double GC_and_WL_Unit_Page_Level::Get_cost_benefit_score(PlaneBookKeepingType* pbke,
		flash_block_ID_type block_id, unsigned int& valid_pages, double& utilization, unsigned long long& age)
	{
		Block_Pool_Slot_Type* block = &pbke->Blocks[block_id];
		valid_pages = block->Current_page_write_index - block->Invalid_page_count;
		utilization = (double)valid_pages / (double)pages_no_per_block;
		age = Get_block_age(pbke, block_id);

		if (valid_pages == 0) {
			return std::numeric_limits<double>::infinity();
		}
		if (utilization >= 1.0) {
			return 0.0;
		}
		return (double)std::max(1ULL, age) * (1.0 - utilization) / (1.0 + utilization);
	}

	GC_and_WL_Unit_Page_Level::Victim_Selection_Result GC_and_WL_Unit_Page_Level::SelectVictimGreedy(
		PlaneBookKeepingType* pbke, const std::vector<flash_block_ID_type>& candidates)
	{
		auto start = std::chrono::high_resolution_clock::now();
		Victim_Selection_Result result = {};
		result.Candidate_count = (unsigned int)candidates.size();
		result.Inspected_count = (unsigned int)candidates.size();

		for (auto block_id : candidates) {
			Block_Pool_Slot_Type* block = &pbke->Blocks[block_id];
			uint64_t current_seq = block_manager->Get_global_host_page_write_seq();
			uint64_t close_age = current_seq >= block->Close_seq ? current_seq - block->Close_seq : 0;
			if (!result.Found
				|| block->Invalid_page_count > result.Invalid_pages
				|| (block->Invalid_page_count == result.Invalid_pages && close_age >
					(block_manager->Get_global_host_page_write_seq() - pbke->Blocks[result.Block_id].Close_seq))
				|| (block->Invalid_page_count == result.Invalid_pages && close_age ==
					(block_manager->Get_global_host_page_write_seq() - pbke->Blocks[result.Block_id].Close_seq)
					&& block_id < result.Block_id)) {
				result.Found = true;
				result.Block_id = block_id;
				result.Invalid_pages = block->Invalid_page_count;
			}
		}

		if (result.Found) {
			result.Cost_benefit_score = Get_cost_benefit_score(pbke, result.Block_id,
				result.Valid_pages, result.Utilization, result.Age);
		}
		result.Execution_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::high_resolution_clock::now() - start).count();
		return result;
	}

	GC_and_WL_Unit_Page_Level::Victim_Selection_Result GC_and_WL_Unit_Page_Level::SelectVictimCostBenefit(
		PlaneBookKeepingType* pbke, const std::vector<flash_block_ID_type>& candidates)
	{
		auto start = std::chrono::high_resolution_clock::now();
		Victim_Selection_Result result = {};
		result.Candidate_count = (unsigned int)candidates.size();
		result.Inspected_count = (unsigned int)candidates.size();

		for (auto block_id : candidates) {
			unsigned int valid_pages;
			double utilization;
			unsigned long long age;
			double score = Get_cost_benefit_score(pbke, block_id, valid_pages, utilization, age);
			Block_Pool_Slot_Type* block = &pbke->Blocks[block_id];
			if (!result.Found
				|| score > result.Cost_benefit_score
				|| (score == result.Cost_benefit_score && block->Invalid_page_count > result.Invalid_pages)
				|| (score == result.Cost_benefit_score && block->Invalid_page_count == result.Invalid_pages
					&& age > result.Age)
				|| (score == result.Cost_benefit_score && block->Invalid_page_count == result.Invalid_pages
					&& age == result.Age && block_id < result.Block_id)) {
				result.Found = true;
				result.Block_id = block_id;
				result.Valid_pages = valid_pages;
				result.Invalid_pages = block->Invalid_page_count;
				result.Utilization = utilization;
				result.Age = age;
				result.Cost_benefit_score = score;
			}
		}

		result.Execution_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::high_resolution_clock::now() - start).count();
		return result;
	}

	GC_and_WL_Unit_Page_Level::Victim_Selection_Result GC_and_WL_Unit_Page_Level::SelectVictimCCB(
		PlaneBookKeepingType* pbke, const NVM::FlashMemory::Physical_Page_Address& plane_address)
	{
		auto start = std::chrono::high_resolution_clock::now();
		Victim_Selection_Result result = {};
		size_t plane_index = Get_plane_index(plane_address);
		for (unsigned int valid_pages = 0; valid_pages < pages_no_per_block; valid_pages++) {
			auto& bucket = ccb_buckets[plane_index][valid_pages];
			for (auto it = bucket.begin(); it != bucket.end(); ++it) {
				result.Inspected_count++;
				flash_block_ID_type block_id = *it;
				if (!Is_eligible_victim_block(pbke, block_id)) continue;
				unsigned int candidate_valid; double utilization; unsigned long long age;
				double score = Get_cost_benefit_score(pbke, block_id, candidate_valid, utilization, age);
				Block_Pool_Slot_Type* block = &pbke->Blocks[block_id];
				if (!result.Found || score > result.Cost_benefit_score
					|| (score == result.Cost_benefit_score && block->Invalid_page_count > result.Invalid_pages)
					|| (score == result.Cost_benefit_score && block->Invalid_page_count == result.Invalid_pages && age > result.Age)
					|| (score == result.Cost_benefit_score && block->Invalid_page_count == result.Invalid_pages
						&& age == result.Age && block_id < result.Block_id)) {
					result.Found=true; result.Block_id=block_id; result.Valid_pages=candidate_valid;
					result.Invalid_pages=block->Invalid_page_count; result.Utilization=utilization;
					result.Age=age; result.Cost_benefit_score=score;
				}
				break;
			}
		}
		result.Candidate_count=result.Inspected_count;
		result.Execution_time_ns=std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::high_resolution_clock::now()-start).count();
		return result;
	}

	GC_and_WL_Unit_Page_Level::Victim_Selection_Result GC_and_WL_Unit_Page_Level::SelectVictimDChoiceGreedy(
		PlaneBookKeepingType* pbke, const std::vector<flash_block_ID_type>& eligible)
	{
		auto start = std::chrono::high_resolution_clock::now();
		std::vector<flash_block_ID_type> sample = eligible;
		std::shuffle(sample.begin(), sample.end(), gc_random_engine);
		if (sample.size() > gc_d_choices) {
			sample.resize(gc_d_choices);
		}
		Victim_Selection_Result result = SelectVictimGreedy(pbke, sample);
		result.Candidate_count = (unsigned int)eligible.size();
		result.Inspected_count = (unsigned int)sample.size();
		result.Execution_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::high_resolution_clock::now() - start).count();
		return result;
	}

	GC_and_WL_Unit_Page_Level::Victim_Selection_Result GC_and_WL_Unit_Page_Level::SelectVictimDChoiceCostBenefit(
		PlaneBookKeepingType* pbke, const std::vector<flash_block_ID_type>& eligible)
	{
		auto start = std::chrono::high_resolution_clock::now();
		std::vector<flash_block_ID_type> sample = eligible;
		std::shuffle(sample.begin(), sample.end(), gc_random_engine);
		if (sample.size() > gc_d_choices) {
			sample.resize(gc_d_choices);
		}
		Victim_Selection_Result result = SelectVictimCostBenefit(pbke, sample);
		result.Candidate_count = (unsigned int)eligible.size();
		result.Inspected_count = (unsigned int)sample.size();
		result.Execution_time_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::high_resolution_clock::now() - start).count();
		return result;
	}

	void GC_and_WL_Unit_Page_Level::Log_victim_selection(const Victim_Selection_Result& result)
	{
		if (!gc_debug_logging || !result.Found) {
			return;
		}

		const char* policy = "UNKNOWN";
		const char* age_mode = "CLOSE";
		switch (block_selection_policy) {
			case GC_Block_Selection_Policy_Type::GREEDY: policy = "GREEDY"; break;
			case GC_Block_Selection_Policy_Type::COST_BENEFIT: policy = "COST_BENEFIT"; break;
			case GC_Block_Selection_Policy_Type::D_CHOICE_GREEDY: policy = "D_CHOICE_GREEDY"; break;
			case GC_Block_Selection_Policy_Type::D_CHOICE_COST_BENEFIT: policy = "D_CHOICE_COST_BENEFIT"; break;
			case GC_Block_Selection_Policy_Type::D_CHOICE: policy = "D_CHOICE"; break;
			case GC_Block_Selection_Policy_Type::RGA: policy = "RGA"; break;
			case GC_Block_Selection_Policy_Type::RANDOM: policy = "RANDOM"; break;
			case GC_Block_Selection_Policy_Type::RANDOM_P: policy = "RANDOM_P"; break;
			case GC_Block_Selection_Policy_Type::RANDOM_PP: policy = "RANDOM_PP"; break;
			case GC_Block_Selection_Policy_Type::FIFO: policy = "FIFO"; break;
			case GC_Block_Selection_Policy_Type::CCB: policy = "CCB"; break;
		}
		switch (gc_age_mode) {
			case GC_Age_Mode_Type::ALLOCATION: age_mode = "ALLOCATION"; break;
			case GC_Age_Mode_Type::CLOSE: age_mode = "CLOSE"; break;
			case GC_Age_Mode_Type::YOUNGEST_VALID: age_mode = "YOUNGEST_VALID"; break;
			case GC_Age_Mode_Type::LAST_INVALIDATION: age_mode = "LAST_INVALIDATION"; break;
		}

		std::cout << "GC_VICTIM_SELECTION"
			<< " policy=" << policy
			<< " age_mode=" << age_mode
			<< " event=" << gc_event_number
			<< " candidates=" << result.Candidate_count
			<< " inspected=" << result.Inspected_count
			<< " block=" << result.Block_id
			<< " valid_pages=" << result.Valid_pages
			<< " invalid_pages=" << result.Invalid_pages
			<< " utilization=" << std::setprecision(12) << result.Utilization
			<< " age=" << result.Age
			<< " cost_benefit_score=" << result.Cost_benefit_score
			<< " d=" << gc_d_choices
			<< " random_seed=" << gc_random_seed
			<< " selection_time_ns=" << result.Execution_time_ns
			<< " host_completed_requests=" << Stats::Host_p99_sample_count()
			<< std::endl;
	}

	void GC_and_WL_Unit_Page_Level::Check_gc_required(const unsigned int free_block_pool_size,
		const NVM::FlashMemory::Physical_Page_Address& plane_address)
	{
		const bool in_replay = readtoll::readonly_measurement();
		PlaneBookKeepingType* pbke = block_manager->Get_plane_bookkeeping_entry(plane_address);
		// Read-disturb and retention refresh share the physical block-copy/erase
		// path. Each trigger is independent and a block can have only one owner.
		// Only this block's read/program exposure changes at its completion.
		// A deferred refresh is retried by the same block's last program
		// completion. Avoid a full-plane scan on every completed NAND read.
		flash_block_ID_type id = plane_address.BlockID;
		if (in_replay) {
			if (id < block_no_per_plane) {
				const auto& block = pbke->Blocks[id];
				if (block.Read_refresh_threshold && block.Read_count >= block.Read_refresh_threshold &&
					block.Current_page_write_index && !block.Has_ongoing_gc_wl) pbke->READTOLL_due_refresh.insert(id);
			}
			// Finish the current physical operation before giving its plane's GC
			// write frontier to another owner. Retain any threshold crossings.
			if (pbke->READTOLL_active_moves || !pbke->Ongoing_erase_operations.empty()) return;
			id = block_no_per_plane;
			for (auto it = pbke->READTOLL_due_refresh.begin(); it != pbke->READTOLL_due_refresh.end();) {
				auto& block = pbke->Blocks[*it];
				if (!block.Current_page_write_index || block.Has_ongoing_gc_wl ||
					(!block.READTOLL_retention_due && (!block.Read_refresh_threshold || block.Read_count < block.Read_refresh_threshold))) {
					it = pbke->READTOLL_due_refresh.erase(it);
				} else if (block.Ongoing_user_program_count || block.READTOLL_migration_pins) {
					++it;
				} else {
                    if (block.READTOLL_retention_due) {
						auto pending = plane_address;
						pending.BlockID = *it;
						block.READTOLL_retention_due = retention_due_now(pending);
						if (!block.READTOLL_retention_due && (!block.Read_refresh_threshold ||
							block.Read_count < block.Read_refresh_threshold)) {
							it = pbke->READTOLL_due_refresh.erase(it);
							continue;
						}
					}
					id = *it;
					pbke->READTOLL_due_refresh.erase(it);
					break;
				}
			}
		}
		if (id < block_no_per_plane &&
			(Device_Parameter_Set::Read_Refresh_Threshold != 0 || pbke->Blocks[id].READTOLL_retention_due)) {
			auto* block = &pbke->Blocks[id];
			if ((block->READTOLL_retention_due || (block->Read_refresh_threshold != 0 && block->Read_count >= block->Read_refresh_threshold))
				&& !block->Has_ongoing_gc_wl && !block->READTOLL_migration_pins && block->Ongoing_user_program_count == 0
				&& block->Current_page_write_index != 0) {

				// Retire a partially written frontier before moving its pages.
				// Mark its unused tail invalid so existing GC accounting applies.
				for (unsigned int stream = 0; stream < block_manager->total_concurrent_streams_no; ++stream) {
					if (pbke->Data_wf[stream] == block) pbke->Data_wf[stream] = NULL;
					if (pbke->GC_wf[stream] == block) pbke->GC_wf[stream] = NULL;
					if (pbke->Translation_wf[stream] == block) pbke->Translation_wf[stream] = NULL;
				}
				if (pbke->Raid_wf == block) pbke->Raid_wf = NULL;
				while (block->Current_page_write_index < pages_no_per_block) {
					unsigned int page = block->Current_page_write_index++;
					block->Invalid_page_bitmap[page / 64] |= uint64_t(1) << (page % 64);
					++block->Invalid_page_count;
					++pbke->Invalid_pages_count;
					--pbke->Free_pages_count;
				}
				block_manager->Record_block_close(block);
				NVM::FlashMemory::Physical_Page_Address victim(plane_address);
				victim.BlockID = id;
				block->Is_read_refresh = true;
				block->READTOLL_retention_refresh = block->READTOLL_retention_due;
				if (block->READTOLL_retention_refresh) ++readtoll_passive.retention_rr_runs;
				if (in_replay && block->Read_refresh_threshold && block->Read_count > block->Read_refresh_threshold)
					readtoll_passive.rr_trigger_excess_passes += block->Read_count - block->Read_refresh_threshold;
				block_manager->GC_WL_started(victim);
				pbke->Ongoing_erase_operations.insert(id);
				address_mapping_unit->Set_barrier_for_accessing_physical_block(victim);
				++Stats::Total_read_refresh_executions;
				if (gc_debug_logging) {
					std::cout << "READ_REFRESH channel=" << victim.ChannelID
						<< " chip=" << victim.ChipID << " die=" << victim.DieID
						<< " plane=" << victim.PlaneID << " block=" << id
						<< " reads=" << block->Read_count
						<< " threshold=" << block->Read_refresh_threshold
						<< " strongest_wordline_limit=" << block->Strongest_wordline_read_limit << std::endl;
				}
				if (block_manager->Can_execute_gc_wl(victim)) create_gc_wl_transaction(victim, pbke);
				return;
			}
		}
		if (!pbke->Ongoing_erase_operations.empty() || free_block_pool_size > block_pool_gc_threshold) return;

		std::vector<flash_block_ID_type> eligible = Get_eligible_victim_blocks(pbke);
		if (eligible.empty()) {
			return;
		}

		Victim_Selection_Result result = {};
        switch (block_selection_policy) {
			case GC_Block_Selection_Policy_Type::GREEDY:
				result = SelectVictimGreedy(pbke, eligible);
				break;
			case GC_Block_Selection_Policy_Type::COST_BENEFIT:
				result = SelectVictimCostBenefit(pbke, eligible);
				break;
			case GC_Block_Selection_Policy_Type::CCB:
				result = SelectVictimCCB(pbke, plane_address);
				break;
			case GC_Block_Selection_Policy_Type::D_CHOICE_GREEDY:
				result = SelectVictimDChoiceGreedy(pbke, eligible);
				break;
			case GC_Block_Selection_Policy_Type::D_CHOICE_COST_BENEFIT:
				result = SelectVictimDChoiceCostBenefit(pbke, eligible);
				break;
			case GC_Block_Selection_Policy_Type::RGA:
			case GC_Block_Selection_Policy_Type::D_CHOICE:
			{
				unsigned int saved_d = gc_d_choices;
				gc_d_choices = rga_set_size;
				result = SelectVictimDChoiceGreedy(pbke, eligible);
				gc_d_choices = saved_d;
				break;
			}
			case GC_Block_Selection_Policy_Type::RANDOM:
			case GC_Block_Selection_Policy_Type::RANDOM_P:
			{
				std::uniform_int_distribution<size_t> distribution(0, eligible.size() - 1);
				std::vector<flash_block_ID_type> sample(1, eligible[distribution(gc_random_engine)]);
				result = SelectVictimGreedy(pbke, sample);
				result.Candidate_count = (unsigned int)eligible.size();
				break;
			}
			case GC_Block_Selection_Policy_Type::RANDOM_PP:
			{
				std::vector<flash_block_ID_type> filtered;
				for (auto block_id : eligible) {
					if (pbke->Blocks[block_id].Invalid_page_count >= random_pp_threshold) {
						filtered.push_back(block_id);
					}
				}
				if (!filtered.empty()) {
					std::uniform_int_distribution<size_t> distribution(0, filtered.size() - 1);
					std::vector<flash_block_ID_type> sample(1, filtered[distribution(gc_random_engine)]);
					result = SelectVictimGreedy(pbke, sample);
					result.Candidate_count = (unsigned int)filtered.size();
				}
				break;
			}
			case GC_Block_Selection_Policy_Type::FIFO:
			{
				std::set<flash_block_ID_type> eligible_set(eligible.begin(), eligible.end());
				while (!pbke->Block_usage_history.empty()) {
					flash_block_ID_type block_id = pbke->Block_usage_history.front();
					pbke->Block_usage_history.pop();
					if (eligible_set.find(block_id) != eligible_set.end()) {
						std::vector<flash_block_ID_type> sample(1, block_id);
						result = SelectVictimGreedy(pbke, sample);
						result.Candidate_count = (unsigned int)eligible.size();
						break;
					}
				}
				break;
			}
		}


		if (!result.Found || result.Block_id >= block_no_per_plane) {
			return;
		}

		flash_block_ID_type gc_candidate_block_id = result.Block_id;
		Block_Pool_Slot_Type* block = &pbke->Blocks[gc_candidate_block_id];
		if (pbke->Ongoing_erase_operations.find(gc_candidate_block_id) != pbke->Ongoing_erase_operations.end()
			|| !is_safe_gc_wl_candidate(pbke, gc_candidate_block_id)
			|| block->Current_page_write_index != pages_no_per_block
			|| block->Invalid_page_count == 0) {
			return;
		}

		gc_event_number++;
		Stats::Total_gc_victim_candidates += result.Candidate_count;
		Stats::Total_gc_victim_inspected += result.Inspected_count;
		Stats::Total_gc_victim_selection_time_ns += result.Execution_time_ns;
		unsigned int selected_page_count = result.Valid_pages + result.Invalid_pages;
		if (selected_page_count > 0) {
			Stats::Total_gc_selected_invalid_ratio +=
				(double)result.Invalid_pages / (double)selected_page_count;
		}
		Log_victim_selection(result);

		NVM::FlashMemory::Physical_Page_Address gc_candidate_address(plane_address);
		gc_candidate_address.BlockID = gc_candidate_block_id;
		block_manager->GC_WL_started(gc_candidate_address);
		pbke->Ongoing_erase_operations.insert(gc_candidate_block_id);
		address_mapping_unit->Set_barrier_for_accessing_physical_block(gc_candidate_address);
		Stats::Total_gc_executions++;
		if (block_manager->Can_execute_gc_wl(gc_candidate_address)) {
			create_gc_wl_transaction(gc_candidate_address, pbke);
		}
	}
}
