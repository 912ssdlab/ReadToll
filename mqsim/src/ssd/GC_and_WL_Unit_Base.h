#ifndef GC_AND_WL_UNIT_BASE_H
#define GC_AND_WL_UNIT_BASE_H

#include "../sim/Sim_Object.h"
#include "../nvm_chip/flash_memory/Flash_Chip.h"
#include "../nvm_chip/flash_memory/Physical_Page_Address.h"
#include "Address_Mapping_Unit_Base.h"
#include "Flash_Block_Manager_Base.h"
#include "TSU_Base.h"
#include "NVM_PHY_ONFI.h"

#include <stdlib.h>
#include <map>

namespace readtoll {
	struct MigrationCandidate;
	struct MigrationLocation;
	enum class DispatchResult;
}

namespace SSD_Components
{
	enum class GC_Block_Selection_Policy_Type {
		GREEDY,
		RGA,						/*The randomized-greedy algorithm described in: "B. Van Houdt, A Mean Field Model
									for a Class of Garbage Collection Algorithms in Flash - based Solid State Drives,
									SIGMETRICS, 2013" and "Stochastic Modeling of Large-Scale Solid-State Storage
									Systems: Analysis, Design Tradeoffs and Optimization, SIGMETRICS, 2013".*/
		D_CHOICE,				/*Legacy randomized greedy policy.*/
		D_CHOICE_GREEDY,		/*Uniformly samples d eligible blocks, then applies GREEDY.*/
		D_CHOICE_COST_BENEFIT,	/*Uniformly samples d eligible blocks, then applies COST_BENEFIT.*/
		RANDOM, RANDOM_P, RANDOM_PP,/*The RANDOM, RANDOM+, and RANDOM++ algorithms described in: "B. Van Houdt, A Mean
									Field Model  for a Class of Garbage Collection Algorithms in Flash - based Solid
									State Drives, SIGMETRICS, 2013".*/
		FIFO,						/*The FIFO algortihm described in P. Desnoyers, "Analytic  Modeling  of  SSD Write
									Performance, SYSTOR, 2012".*/
		COST_BENEFIT,			/*Selects the block with the maximum age-adjusted reclaiming benefit.*/
		CCB						/*Constant-time Cost-Benefit using valid-page buckets ordered by invalidation age.*/
	};

	enum class GC_Age_Mode_Type {
		ALLOCATION,
		CLOSE,
		YOUNGEST_VALID,
		LAST_INVALIDATION
	};

	class Address_Mapping_Unit_Base;
	class Flash_Block_Manager_Base;
	class TSU_Base;
	class NVM_PHY_ONFI;
	class PlaneBookKeepingType;
	class Block_Pool_Slot_Type;
	struct ReadTollMigrationTotals {
		uint64_t reads = 0, writes = 0, committed = 0, aborted = 0;
		uint64_t cross_block_committed = 0, sequential_gc_frontier_committed = 0;
		uint64_t source_ldpc_ns = 0, read_array_ns = 0, program_array_ns = 0;
		uint64_t read_bytes = 0, write_bytes = 0, inflight = 0, peak_inflight = 0;
	};
	struct ReadTollReadService {
		uint64_t reads = 0, passes = 0, nominal_ns = 0, applied_ns = 0;
	};
	struct ReadTollPassiveTotals {
		uint64_t foreground_above_table_reads = 0;
		ReadTollReadService fg, gc, rr, migration, other;
		uint64_t gc_writes = 0, rr_writes = 0, gc_erases = 0, rr_erases = 0;
		uint64_t rr_trigger_excess_passes = 0;
		uint64_t retention_rr_runs = 0, retention_rr_writes = 0, retention_rr_erases = 0;
	};

	/*
	* This class implements thet the Garbage Collection and Wear Leveling module of MQSim.
	*/
	class GC_and_WL_Unit_Base : public MQSimEngine::Sim_Object
	{
	public:
		GC_and_WL_Unit_Base(const sim_object_id_type& id, 
			Address_Mapping_Unit_Base* address_mapping_unit, Flash_Block_Manager_Base* block_manager, TSU_Base* tsu, NVM_PHY_ONFI* flash_controller,
			GC_Block_Selection_Policy_Type block_selection_policy, GC_Age_Mode_Type gc_age_mode,
			unsigned int gc_d_choices, unsigned int gc_random_seed, bool gc_debug_logging,
			double gc_threshold,	bool preemptible_gc_enabled, double gc_hard_threshold,
			unsigned int channel_count, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die,
			unsigned int block_no_per_plane, unsigned int page_no_per_block, unsigned int sector_no_per_page,
			bool use_copyback, double rho, unsigned int max_ongoing_gc_reqs_per_plane,
			bool dynamic_wearleveling_enabled, bool static_wearleveling_enabled, unsigned int static_wearleveling_threshold, int seed);
		
		virtual ~GC_and_WL_Unit_Base() = default;

		void Setup_triggers();
		static uint64_t Readonly_warm_fingerprint();
		static ReadTollMigrationTotals READTOLL_migration_totals();
		static ReadTollPassiveTotals READTOLL_passive_totals();
		static std::pair<unsigned,unsigned> READTOLL_free_block_range();
		unsigned READTOLL_gc_hard_block_threshold() const { return block_pool_gc_hard_threshold; }
		static void READTOLL_dispatch_migrations();
		static void begin_retention_round(sim_time_type end);
		static void end_retention_arrivals();
		static void wake_retention();
		void Start_simulation();
		void Validate_simulation_config();
		void Execute_simulator_event(MQSimEngine::Sim_Event*);

		virtual bool GC_is_in_urgent_mode(const NVM::FlashMemory::Flash_Chip*) = 0;
		virtual void Check_gc_required(const unsigned int BlockPoolSize, const NVM::FlashMemory::Physical_Page_Address& planeAddress) = 0;
		virtual void Notify_page_invalidation(const NVM::FlashMemory::Physical_Page_Address&, unsigned int) {}
		virtual void Notify_block_erased(const NVM::FlashMemory::Physical_Page_Address&) {}
		GC_Block_Selection_Policy_Type Get_gc_policy();
		unsigned int Get_GC_policy_specific_parameter();//Returns the parameter specific to the GC block selection policy: threshold for random_pp, set_size for RGA
		unsigned int Get_minimum_number_of_free_pages_before_GC();
		bool Use_dynamic_wearleveling();
		bool Use_static_wearleveling();
		bool Stop_servicing_writes(const NVM::FlashMemory::Physical_Page_Address& plane_address);
		bool is_safe_gc_wl_candidate(const PlaneBookKeepingType* pbke, const flash_block_ID_type gc_wl_candidate_block_id);//Checks if block_address is a safe candidate for gc execution, i.e., 1) it is not a write frontier, and 2) there is no ongoing program operation
	protected:
		GC_Block_Selection_Policy_Type block_selection_policy;
		GC_Age_Mode_Type gc_age_mode;
		unsigned int gc_d_choices;
		unsigned int gc_random_seed;
		bool gc_debug_logging;
		static GC_and_WL_Unit_Base * _my_instance;
		struct MigrationMove {
			NVM::FlashMemory::Physical_Page_Address source, destination;
			PPA_type source_ppa;
			bool urgent, gc_frontier;
		};
		std::map<std::pair<stream_id_type,LPA_type>, MigrationMove> readtoll_moves;
		ReadTollMigrationTotals readtoll_totals;
		ReadTollPassiveTotals readtoll_passive;
		bool readtoll_resolve(unsigned stream, LPA_type lpa, readtoll::MigrationLocation& out);
		readtoll::DispatchResult readtoll_start_move(const readtoll::MigrationCandidate& candidate);
		readtoll::DispatchResult readtoll_issue_move(const readtoll::MigrationCandidate& candidate,
			const NVM::FlashMemory::Physical_Page_Address& source, const NVM::FlashMemory::Physical_Page_Address& destination,
			bool gc_frontier, page_status_type written);
		void readtoll_move_completed(NVM_Transaction_Flash* tr);
		void dispatch_retention(MQSimEngine::Sim_Event* event);
		void update_retention_alarm(NVM::FlashMemory::Physical_Page_Address address, bool erased);
		bool retention_due_now(NVM::FlashMemory::Physical_Page_Address address);
		double block_expiry(NVM::FlashMemory::Physical_Page_Address address);
		void retention_source_moved(NVM::FlashMemory::Physical_Page_Address source);
		NVM_PHY_ONFI* flash_controller;
		Address_Mapping_Unit_Base* address_mapping_unit;
		Flash_Block_Manager_Base* block_manager;
		TSU_Base* tsu;
		
		bool force_gc;
		double gc_threshold;//As the ratio of free pages to the total number of physical pages
		unsigned int block_pool_gc_threshold;
		static void handle_transaction_serviced_signal_from_PHY(NVM_Transaction_Flash* transaction);
		static void handle_read_execution_started(NVM_Transaction_Flash_RD* read, sim_time_type base_tR);
        static void handle_copyback_read_completed(NVM_Transaction_Flash* write);
		static void gc_continue(NVM_Transaction_Flash* transaction, PlaneBookKeepingType* pbke);
		static void create_gc_wl_transaction(NVM::FlashMemory::Physical_Page_Address gc_wl_candidate_address, PlaneBookKeepingType* pbke);
		bool check_static_wl_required(const NVM::FlashMemory::Physical_Page_Address plane_address);
		void run_static_wearleveling(const NVM::FlashMemory::Physical_Page_Address plane_address);
		bool Stop_servicing_writes_inter(const NVM::FlashMemory::Physical_Page_Address& plane_address);
		bool use_copyback;
		bool dynamic_wearleveling_enabled;
		bool static_wearleveling_enabled;
		unsigned int static_wearleveling_threshold;

		//Used to implement: "Preemptible I/O Scheduling of Garbage Collection for Solid State Drives", TCAD 2013.
		bool preemptible_gc_enabled;
		double gc_hard_threshold;
		unsigned int block_pool_gc_hard_threshold;
		unsigned int max_ongoing_gc_reqs_per_plane;//This value has two important usages: 1) maximum number of concurrent gc operations per plane, and 2) the value that determines urgent GC execution when there is a shortage of flash blocks. If the block bool size drops below this value, all incomming user writes should be blocked

		//Following variabels are used based on the type of GC block selection policy
		unsigned int rga_set_size;//The number of random flash blocks that are radnomly selected 
		Utils::RandomGenerator random_generator;
		std::queue<Block_Pool_Slot_Type*> block_usage_fifo;
		unsigned int random_pp_threshold;

		unsigned int channel_count;
		unsigned int chip_no_per_channel;
		unsigned int die_no_per_chip;
		unsigned int plane_no_per_die;
		unsigned int block_no_per_plane;
		unsigned int pages_no_per_block;
		unsigned int sector_no_per_page;

	};
}

#endif // !GC_AND_WL_UNIT_BASE_H
