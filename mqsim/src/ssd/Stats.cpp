#include "Stats.h"
#include <algorithm>


namespace SSD_Components
{
    uint64_t Stats::Total_completed_physical_read_transactions = 0;
    uint64_t Stats::Foreground_NAND_base_reads = 0, Stats::Extra_retry_reads = 0, Stats::Foreground_retry_bins[7] = {};
    sim_time_type Stats::Retry_extra_read_service_time = 0;
    sim_time_type Stats::READTOLL_fg_nominal_ldpc_ns = 0, Stats::READTOLL_fg_applied_ldpc_ns = 0;
    sim_time_type Stats::READTOLL_internal_nominal_ldpc_ns = 0, Stats::READTOLL_internal_applied_ldpc_ns = 0;
    uint64_t Stats::Internal_clearing_reads = 0, Stats::Internal_rr_reads = 0, Stats::Internal_gc_reads = 0, Stats::Internal_metadata_reads = 0, Stats::Internal_other_reads = 0;
	unsigned long Stats::IssuedReadCMD = 0;
	unsigned long Stats::IssuedCopybackReadCMD = 0;
	unsigned long Stats::IssuedInterleaveReadCMD = 0;
	unsigned long Stats::IssuedMultiplaneReadCMD = 0;
	unsigned long Stats::IssuedMultiplaneCopybackReadCMD = 0;
	unsigned long Stats::IssuedProgramCMD = 0;
	unsigned long Stats::IssuedInterleaveProgramCMD = 0;
	unsigned long Stats::IssuedMultiplaneProgramCMD = 0;
	unsigned long Stats::IssuedMultiplaneCopybackProgramCMD = 0;
	unsigned long Stats::IssuedInterleaveMultiplaneProgramCMD = 0;
	unsigned long Stats::IssuedSuspendProgramCMD = 0;
	unsigned long Stats::IssuedCopybackProgramCMD = 0;
	unsigned long Stats::IssuedEraseCMD = 0;
	unsigned long Stats::IssuedInterleaveEraseCMD = 0;
	unsigned long Stats::IssuedMultiplaneEraseCMD = 0;
	unsigned long Stats::IssuedInterleaveMultiplaneEraseCMD = 0;
	unsigned long Stats::IssuedSuspendEraseCMD = 0;
	unsigned long Stats::Total_flash_reads_for_mapping = 0;
	unsigned long Stats::Total_flash_repeat_reads_for_mapping = 0;
	unsigned long Stats::Total_flash_writes_for_mapping = 0;
	unsigned long Stats::Total_flash_reads_for_mapping_per_stream[MAX_SUPPORT_STREAMS] = { 0 };
	unsigned long Stats::Total_flash_writes_for_mapping_per_stream[MAX_SUPPORT_STREAMS] = { 0 };
	unsigned int***** Stats::Block_erase_histogram;
	unsigned int  Stats::CMT_hits = 0, Stats::readTR_CMT_hits = 0, Stats::writeTR_CMT_hits = 0;
	unsigned int  Stats::CMT_miss = 0, Stats::readTR_CMT_miss = 0, Stats::writeTR_CMT_miss = 0;
	unsigned int  Stats::total_CMT_queries = 0, Stats::total_readTR_CMT_queries = 0, Stats::total_writeTR_CMT_queries = 0;

	uint64_t Stats::Total_read_refresh_executions = 0, Stats::Total_read_refresh_completions = 0, Stats::Total_page_movements_for_read_refresh = 0;
	unsigned int Stats::Total_gc_executions = 0, Stats::Total_gc_executions_per_stream[MAX_SUPPORT_STREAMS] = { 0 };
	unsigned int Stats::Total_page_movements_for_gc = 0, Stats::Total_gc_page_movements_per_stream[MAX_SUPPORT_STREAMS] = { 0 };
	unsigned long long Stats::Total_gc_victim_candidates = 0;
	unsigned long long Stats::Total_gc_victim_inspected = 0;
	unsigned long long Stats::Total_gc_victim_selection_time_ns = 0;
	double Stats::Total_gc_selected_invalid_ratio = 0.0;
	std::vector<sim_time_type> Stats::Host_response_window;
	sim_time_type Stats::Published_host_p99_ns = 0;
	unsigned long long Stats::Total_host_response_samples = 0;
	std::vector<sim_time_type> Stats::Queue_wait_samples[9];
	sim_time_type Stats::Published_queue_wait_p99_ns[9] = { 0 };
	sim_time_type Stats::Published_queue_wait_overall_p99_ns = 0;
	sim_time_type Stats::Initial_queue_wait_limit_ns = 0;
	unsigned int Stats::Queue_wait_window_samples = 0;

	unsigned int Stats::Total_wl_executions = 0, Stats::Total_wl_executions_per_stream[MAX_SUPPORT_STREAMS] = { 0 };
	unsigned int Stats::Total_page_movements_for_wl = 0, Stats::Total_wl_page_movements_per_stream[MAX_SUPPORT_STREAMS] = { 0 };

	unsigned int Stats::CMT_hits_per_stream[MAX_SUPPORT_STREAMS] = { 0 }, Stats::readTR_CMT_hits_per_stream[MAX_SUPPORT_STREAMS] = { 0 }, Stats::writeTR_CMT_hits_per_stream[MAX_SUPPORT_STREAMS] = { 0 };
	unsigned int Stats::CMT_miss_per_stream[MAX_SUPPORT_STREAMS] = { 0 }, Stats::readTR_CMT_miss_per_stream[MAX_SUPPORT_STREAMS] = { 0 }, Stats::writeTR_CMT_miss_per_stream[MAX_SUPPORT_STREAMS] = { 0 };
	unsigned int Stats::total_CMT_queries_per_stream[MAX_SUPPORT_STREAMS] = { 0 }, Stats::total_readTR_CMT_queries_per_stream[MAX_SUPPORT_STREAMS] = { 0 }, Stats::total_writeTR_CMT_queries_per_stream[MAX_SUPPORT_STREAMS] = { 0 };

	void Stats::Record_host_response_time(sim_time_type response_time)
	{
		const size_t window_size = 4096;
		Host_response_window.push_back(response_time);
		Total_host_response_samples++;
		if (Host_response_window.size() < window_size) return;

		std::vector<sim_time_type> sorted = Host_response_window;
		std::sort(sorted.begin(), sorted.end());
		const size_t rank = (99 * sorted.size() + 99) / 100; // nearest-rank P99
		Published_host_p99_ns = sorted[rank - 1];
		Host_response_window.clear();
	}

	bool Stats::Host_p99_ready() { return Published_host_p99_ns > 0; }
	sim_time_type Stats::Host_p99_ns() { return Published_host_p99_ns; }
	unsigned long long Stats::Host_p99_sample_count() { return Total_host_response_samples; }

	void Stats::Record_queue_wait_sample(uint64_t queue_depth, sim_time_type wait_time)
	{
		const unsigned int bin = (unsigned int)std::min<uint64_t>(8, queue_depth / 128);
		Queue_wait_samples[bin].push_back(wait_time);
		if (++Queue_wait_window_samples < 4096) return;
		std::vector<sim_time_type> all;
		for (unsigned int i = 0; i < 9; i++) {
			if (!Queue_wait_samples[i].empty()) {
				std::sort(Queue_wait_samples[i].begin(), Queue_wait_samples[i].end());
				size_t rank = (99 * Queue_wait_samples[i].size() + 99) / 100;
				Published_queue_wait_p99_ns[i] = Queue_wait_samples[i][rank - 1];
				all.insert(all.end(), Queue_wait_samples[i].begin(), Queue_wait_samples[i].end());
				Queue_wait_samples[i].clear();
			}
		}
		std::sort(all.begin(), all.end());
		size_t rank = (99 * all.size() + 99) / 100;
		Published_queue_wait_overall_p99_ns = all[rank - 1];
		if (Initial_queue_wait_limit_ns == 0) Initial_queue_wait_limit_ns = Published_queue_wait_overall_p99_ns;
		Queue_wait_window_samples = 0;
	}

	bool Stats::Queue_wait_model_ready() { return Initial_queue_wait_limit_ns > 0; }
	sim_time_type Stats::Queue_wait_p99_ns(uint64_t queue_depth)
	{
		const unsigned int bin = (unsigned int)std::min<uint64_t>(8, queue_depth / 128);
		return Published_queue_wait_p99_ns[bin] > 0
			? Published_queue_wait_p99_ns[bin] : Published_queue_wait_overall_p99_ns;
	}
	sim_time_type Stats::Queue_wait_limit_ns() { return Initial_queue_wait_limit_ns; }

	void Stats::Init_stats(unsigned int channel_no, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die, 
		unsigned int block_no_per_plane, unsigned int page_no_per_block, unsigned int max_allowed_block_erase_count)
	{
		Block_erase_histogram = new unsigned int ****[channel_no];
		for (unsigned int channel_cntr = 0; channel_cntr < channel_no; channel_cntr++) {
			Block_erase_histogram[channel_cntr] = new unsigned int***[chip_no_per_channel];
			for (unsigned int chip_cntr = 0; chip_cntr < chip_no_per_channel; chip_cntr++) {
				Block_erase_histogram[channel_cntr][chip_cntr] = new unsigned int**[die_no_per_chip];
				for (unsigned int die_cntr = 0; die_cntr < die_no_per_chip; die_cntr++) {
					Block_erase_histogram[channel_cntr][chip_cntr][die_cntr] = new unsigned int*[plane_no_per_die];
					for (unsigned int plane_cntr = 0; plane_cntr < plane_no_per_die; plane_cntr++) {
						// Each block registers its starting wear during construction. The last bin includes wear at or above the limit.
						Block_erase_histogram[channel_cntr][chip_cntr][die_cntr][plane_cntr] = new unsigned int[std::size_t(max_allowed_block_erase_count) + 1]();
					}
				}
			}
		}

		IssuedReadCMD = 0; IssuedCopybackReadCMD = 0; IssuedInterleaveReadCMD = 0; IssuedMultiplaneReadCMD = 0; IssuedMultiplaneCopybackReadCMD = 0;
		IssuedProgramCMD = 0; IssuedInterleaveProgramCMD = 0; IssuedMultiplaneProgramCMD = 0; IssuedMultiplaneCopybackProgramCMD = 0; IssuedInterleaveMultiplaneProgramCMD = 0; IssuedSuspendProgramCMD = 0; IssuedCopybackProgramCMD = 0;
		IssuedEraseCMD = 0; IssuedInterleaveEraseCMD = 0; IssuedMultiplaneEraseCMD = 0; IssuedInterleaveMultiplaneEraseCMD = 0;
		IssuedSuspendEraseCMD = 0;
		Total_flash_reads_for_mapping = 0; Total_flash_writes_for_mapping = 0; 
		Total_flash_repeat_reads_for_mapping = 0;
		CMT_hits = 0; readTR_CMT_hits = 0; writeTR_CMT_hits = 0;
		CMT_miss = 0; readTR_CMT_miss = 0; writeTR_CMT_miss = 0;
		total_CMT_queries = 0; total_readTR_CMT_queries = 0; total_writeTR_CMT_queries = 0;

        Total_completed_physical_read_transactions = Foreground_NAND_base_reads = Extra_retry_reads = 0;
        for (auto& count : Foreground_retry_bins) count = 0;
        Retry_extra_read_service_time = 0;
        READTOLL_fg_nominal_ldpc_ns = READTOLL_fg_applied_ldpc_ns = 0;
        READTOLL_internal_nominal_ldpc_ns = READTOLL_internal_applied_ldpc_ns = 0;
        Internal_clearing_reads = Internal_rr_reads = Internal_gc_reads = Internal_metadata_reads = Internal_other_reads = 0;
		Total_read_refresh_executions = Total_read_refresh_completions = Total_page_movements_for_read_refresh = 0;
		Total_gc_executions = 0;  Total_page_movements_for_gc = 0;
		Total_gc_victim_candidates = 0; Total_gc_victim_inspected = 0;
		Total_gc_victim_selection_time_ns = 0; Total_gc_selected_invalid_ratio = 0.0;
		Host_response_window.clear(); Published_host_p99_ns = 0; Total_host_response_samples = 0;
		for (unsigned int i = 0; i < 9; i++) { Queue_wait_samples[i].clear(); Published_queue_wait_p99_ns[i] = 0; }
		Published_queue_wait_overall_p99_ns = 0; Initial_queue_wait_limit_ns = 0; Queue_wait_window_samples = 0;
		Total_wl_executions = 0;  Total_page_movements_for_wl = 0;

		for (stream_id_type stream_id = 0; stream_id < MAX_SUPPORT_STREAMS; stream_id++) {
			Total_flash_reads_for_mapping_per_stream[stream_id] = 0;
			Total_flash_writes_for_mapping_per_stream[stream_id] = 0;
			CMT_hits_per_stream[stream_id] = 0; readTR_CMT_hits_per_stream[stream_id] = 0; writeTR_CMT_hits_per_stream[stream_id] = 0;
			CMT_miss_per_stream[stream_id] = 0; readTR_CMT_miss_per_stream[stream_id] = 0;  writeTR_CMT_miss_per_stream[stream_id] = 0;
			total_CMT_queries_per_stream[stream_id] = 0; total_readTR_CMT_queries_per_stream[stream_id] = 0; total_writeTR_CMT_queries_per_stream[stream_id] = 0;
			Total_gc_executions_per_stream[stream_id] = 0;
			Total_gc_page_movements_per_stream[stream_id] = 0;
			Total_wl_executions_per_stream[stream_id] = 0;
			Total_wl_page_movements_per_stream[stream_id] = 0;
		}
	}

	void Stats::Clear_stats(unsigned int channel_no, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die,
		unsigned int block_no_per_plane, unsigned int page_no_per_block, unsigned int max_allowed_block_erase_count)
	{
		for (unsigned int channel_cntr = 0; channel_cntr < channel_no; channel_cntr++) {
			for (unsigned int chip_cntr = 0; chip_cntr < chip_no_per_channel; chip_cntr++) {
				for (unsigned int die_cntr = 0; die_cntr < die_no_per_chip; die_cntr++) {
					for (unsigned int plane_cntr = 0; plane_cntr < plane_no_per_die; plane_cntr++) {
						delete[] Block_erase_histogram[channel_cntr][chip_cntr][die_cntr][plane_cntr];
					}
					delete[] Block_erase_histogram[channel_cntr][chip_cntr][die_cntr];
				}
				delete[] Block_erase_histogram[channel_cntr][chip_cntr];
			}
			delete[] Block_erase_histogram[channel_cntr];
		}
		delete[] Block_erase_histogram;
	}
}
