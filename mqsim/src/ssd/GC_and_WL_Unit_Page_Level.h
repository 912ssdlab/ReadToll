#ifndef GC_AND_WL_UNIT_PAGE_LEVEL_H
#define GC_AND_WL_UNIT_PAGE_LEVEL_H

#include "GC_and_WL_Unit_Base.h"
#include "NVM_PHY_ONFI.h"
#include "../utils/RandomGenerator.h"
#include <queue>
#include <list>
#include <random>
#include <vector>


namespace SSD_Components
{
	class GC_and_WL_Unit_Page_Level : public GC_and_WL_Unit_Base
	{
	public:
		GC_and_WL_Unit_Page_Level(const sim_object_id_type& id,
			Address_Mapping_Unit_Base* address_mapping_unit, Flash_Block_Manager_Base* block_manager, TSU_Base* tsu, NVM_PHY_ONFI* flash_controller,
			GC_Block_Selection_Policy_Type block_selection_policy, GC_Age_Mode_Type gc_age_mode,
			unsigned int gc_d_choices, unsigned int gc_random_seed, bool gc_debug_logging,
			double gc_threshold, bool preemptible_gc_enabled, double gc_hard_threshold,
			unsigned int channel_count, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die,
			unsigned int block_no_per_plane, unsigned int page_no_per_block, unsigned int sectors_per_page, 
			bool use_copyback, double rho, unsigned int max_ongoing_gc_reqs_per_plane = 10, 
			bool dynamic_wearleveling_enabled = true, bool static_wearleveling_enabled = true, unsigned int static_wearleveling_threshold = 100, int seed = 432);

		/*This function is used for implementing preemptible GC execution. If for a flash chip the free block
		* pool becomes close to empty, then the GC requests for that flash chip should be prioritized and
		* GC should go on in non-preemptible mode.*/
		bool GC_is_in_urgent_mode(const NVM::FlashMemory::Flash_Chip*);

		void Check_gc_required(const unsigned int free_block_pool_size, const NVM::FlashMemory::Physical_Page_Address& plane_address);
		void Notify_page_invalidation(const NVM::FlashMemory::Physical_Page_Address&, unsigned int);
		void Notify_block_erased(const NVM::FlashMemory::Physical_Page_Address&);
	protected:
		struct Victim_Selection_Result {
			bool Found;
			bool Budget_hit;
			flash_block_ID_type Block_id;
			unsigned int Candidate_count;
			unsigned int Inspected_count;
			unsigned int Valid_pages;
			unsigned int Invalid_pages;
			double Utilization;
			unsigned long long Age;
			double Cost_benefit_score;
			long long Execution_time_ns;
		};

		std::mt19937 gc_random_engine;
		unsigned long long gc_event_number;
		std::vector<std::vector<std::list<flash_block_ID_type>>> ccb_buckets;
		std::vector<int> ccb_bucket_by_block;
		std::vector<std::list<flash_block_ID_type>::iterator> ccb_position_by_block;

		std::vector<flash_block_ID_type> Get_eligible_victim_blocks(PlaneBookKeepingType* pbke);
		unsigned long long Get_block_age(PlaneBookKeepingType* pbke, flash_block_ID_type block_id);
		double Get_cost_benefit_score(PlaneBookKeepingType* pbke, flash_block_ID_type block_id,
			unsigned int& valid_pages, double& utilization, unsigned long long& age);
		Victim_Selection_Result SelectVictimGreedy(PlaneBookKeepingType* pbke,
			const std::vector<flash_block_ID_type>& candidates);
		Victim_Selection_Result SelectVictimCostBenefit(PlaneBookKeepingType* pbke,
			const std::vector<flash_block_ID_type>& candidates);
		Victim_Selection_Result SelectVictimCCB(PlaneBookKeepingType* pbke,
			const NVM::FlashMemory::Physical_Page_Address& plane_address);
		Victim_Selection_Result SelectVictimDChoiceGreedy(PlaneBookKeepingType* pbke,
			const std::vector<flash_block_ID_type>& eligible);
		Victim_Selection_Result SelectVictimDChoiceCostBenefit(PlaneBookKeepingType* pbke,
			const std::vector<flash_block_ID_type>& eligible);
		size_t Get_plane_index(const NVM::FlashMemory::Physical_Page_Address& plane_address) const;
		size_t Get_ccb_state_index(size_t, flash_block_ID_type) const;
		bool Is_eligible_victim_block(PlaneBookKeepingType*, flash_block_ID_type) const;
		void Log_victim_selection(const Victim_Selection_Result& result);
	};
}
#endif // !GC_AND_WL_UNIT_PAGE_LEVEL_H
