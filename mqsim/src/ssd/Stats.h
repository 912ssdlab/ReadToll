#ifndef STATS_H
#define STATS_H

#include "SSD_Defs.h"
#include <vector>

namespace SSD_Components
{
	class Stats
	{
	public:
		static void Init_stats(unsigned int channel_no, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die, unsigned int block_no_per_plane, unsigned int page_no_per_block, unsigned int max_allowed_block_erase_count);
		static void Clear_stats(unsigned int channel_no, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die, unsigned int block_no_per_plane, unsigned int page_no_per_block, unsigned int max_allowed_block_erase_count);
        static uint64_t Total_completed_physical_read_transactions;
        static uint64_t Foreground_NAND_base_reads, Extra_retry_reads, Foreground_retry_bins[7];
        static sim_time_type Retry_extra_read_service_time;
        static sim_time_type READTOLL_fg_nominal_ldpc_ns, READTOLL_fg_applied_ldpc_ns;
        static sim_time_type READTOLL_internal_nominal_ldpc_ns, READTOLL_internal_applied_ldpc_ns;
        static uint64_t Internal_clearing_reads, Internal_rr_reads, Internal_gc_reads, Internal_metadata_reads, Internal_other_reads;
		static unsigned long IssuedReadCMD, IssuedCopybackReadCMD, IssuedInterleaveReadCMD, IssuedMultiplaneReadCMD, IssuedMultiplaneCopybackReadCMD;
		static unsigned long IssuedProgramCMD, IssuedInterleaveProgramCMD, IssuedMultiplaneProgramCMD, IssuedInterleaveMultiplaneProgramCMD, IssuedCopybackProgramCMD, IssuedMultiplaneCopybackProgramCMD;
		static unsigned long IssuedEraseCMD, IssuedInterleaveEraseCMD, IssuedMultiplaneEraseCMD, IssuedInterleaveMultiplaneEraseCMD;

		static unsigned long IssuedSuspendProgramCMD, IssuedSuspendEraseCMD;

		static unsigned long Total_flash_reads_for_mapping, Total_flash_writes_for_mapping;
		static unsigned long Total_flash_reads_for_mapping_per_stream[MAX_SUPPORT_STREAMS], Total_flash_writes_for_mapping_per_stream[MAX_SUPPORT_STREAMS];
		static unsigned long Total_flash_repeat_reads_for_mapping;

		static unsigned int CMT_hits, readTR_CMT_hits, writeTR_CMT_hits;
		static unsigned int CMT_miss, readTR_CMT_miss, writeTR_CMT_miss;
		static unsigned int total_CMT_queries, total_readTR_CMT_queries, total_writeTR_CMT_queries;
		
		static unsigned int CMT_hits_per_stream[MAX_SUPPORT_STREAMS], readTR_CMT_hits_per_stream[MAX_SUPPORT_STREAMS], writeTR_CMT_hits_per_stream[MAX_SUPPORT_STREAMS];
		static unsigned int CMT_miss_per_stream[MAX_SUPPORT_STREAMS], readTR_CMT_miss_per_stream[MAX_SUPPORT_STREAMS], writeTR_CMT_miss_per_stream[MAX_SUPPORT_STREAMS];
		static unsigned int total_CMT_queries_per_stream[MAX_SUPPORT_STREAMS], total_readTR_CMT_queries_per_stream[MAX_SUPPORT_STREAMS], total_writeTR_CMT_queries_per_stream[MAX_SUPPORT_STREAMS];
		

		static uint64_t Total_read_refresh_executions, Total_read_refresh_completions, Total_page_movements_for_read_refresh;
		static unsigned int Total_gc_executions, Total_gc_executions_per_stream[MAX_SUPPORT_STREAMS];
		static unsigned int Total_page_movements_for_gc, Total_gc_page_movements_per_stream[MAX_SUPPORT_STREAMS];
		static unsigned long long Total_gc_victim_candidates;
		static unsigned long long Total_gc_victim_inspected;
		static unsigned long long Total_gc_victim_selection_time_ns;
		static double Total_gc_selected_invalid_ratio;

		// Runtime tail-latency calibration used by the P99-budget GC demo.
		// Response times are recorded in simulator nanoseconds.  Every completed
		// window publishes its P99; victim selection only reads the published value.
		static void Record_host_response_time(sim_time_type response_time);
		static bool Host_p99_ready();
		static sim_time_type Host_p99_ns();
		static unsigned long long Host_p99_sample_count();
		static void Record_queue_wait_sample(uint64_t queue_depth, sim_time_type wait_time);
		static bool Queue_wait_model_ready();
		static sim_time_type Queue_wait_p99_ns(uint64_t queue_depth);
		static sim_time_type Queue_wait_limit_ns();

		static unsigned int Total_wl_executions, Total_wl_executions_per_stream[MAX_SUPPORT_STREAMS];
		static unsigned int Total_page_movements_for_wl, Total_wl_page_movements_per_stream[MAX_SUPPORT_STREAMS];

		static unsigned int***** Block_erase_histogram;

	private:
		static std::vector<sim_time_type> Host_response_window;
		static sim_time_type Published_host_p99_ns;
		static unsigned long long Total_host_response_samples;
		static std::vector<sim_time_type> Queue_wait_samples[9];
		static sim_time_type Published_queue_wait_p99_ns[9];
		static sim_time_type Published_queue_wait_overall_p99_ns;
		static sim_time_type Initial_queue_wait_limit_ns;
		static unsigned int Queue_wait_window_samples;
	};
}

#endif // !STATS_H
