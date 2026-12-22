#ifndef IO_FLOW_TRACE_BASED_H
#define IO_FLOW_TRACE_BASED_H

#include <string>
#include <iostream>
#include <fstream>
#include "IO_Flow_Base.h"
#include "ASCII_Trace_Definition.h"

namespace Host_Components
{
class IO_Flow_Trace_Based : public IO_Flow_Base
{
public:
	IO_Flow_Trace_Based(const sim_object_id_type &name, uint16_t flow_id, LHA_type start_lsa_on_device, LHA_type end_lsa_on_device, uint16_t io_queue_id,
						uint16_t nvme_submission_queue_size, uint16_t nvme_completion_queue_size, IO_Flow_Priority_Class::Priority priority_class, double initial_occupancy_ratio,
						std::string trace_file_path, Trace_Time_Unit time_unit, unsigned int total_replay_count, unsigned int percentage_to_be_simulated,
						HostInterface_Types SSD_device_type, PCIe_Root_Complex *pcie_root_complex, SATA_HBA *sata_hba,
						bool enabled_logging, sim_time_type logging_period, std::string logging_file_path,
						long double timestamp_compression_factor = 1.0L, bool phased_readonly = false);
	~IO_Flow_Trace_Based();
	Host_IO_Request *Generate_next_request();
	void NVMe_consume_io_request(Completion_Queue_Entry *);
	void SATA_consume_io_request(Host_IO_Request *);
	void Start_simulation();
	void Validate_simulation_config();
	void Execute_simulator_event(MQSimEngine::Sim_Event *);
	void Get_statistics(Utils::Workload_Statistics &stats, LPA_type (*Convert_host_logical_address_to_device_address)(LHA_type lha),
						page_status_type (*Find_NVM_subunit_access_bitmap)(LHA_type lha));

private:
	Trace_Time_Unit time_unit;
	long double timestamp_compression_factor;
	long double Parse_trace_timestamp(const std::string& timestamp) const;
	long double Scale_timestamp_ns(long double timestamp) const;
	sim_time_type Trace_arrival_time(const std::string& timestamp) const;
	unsigned int percentage_to_be_simulated;
	std::string trace_file_path;
	std::ifstream trace_file;
	unsigned int total_replay_no, replay_counter;
	unsigned int total_requests_in_file;
	uint64_t trace_lines_processed = 0, trace_lines_to_process = 0;
	std::vector<std::string> current_trace_line;
	long double time_offset; // Original trace units: combine replay offsets before division.
	long double replay_duration = 0.0L;
	bool phased_readonly, initial_readonly;
	unsigned Readonly_phase_number() const;
	bool Phase_includes_writes() const;
	bool phase_end_reached = false;
	sim_time_type phase_start_ns = 0;
	std::size_t phase_read_begin = 0;
	unsigned int phase_write_begin = 0, phase_reads_in_trace = 0;
	void Begin_readonly_round();
	void Schedule_next_phased_request();
	void Finish_readonly_round();
	void Report_device_read_latency(unsigned phase);
	sim_time_type Phase_arrival_time(long double trace_timestamp) const;
};
} // namespace Host_Components

#endif // !IO_FLOW_TRACE_BASED_H
