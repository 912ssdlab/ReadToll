#include "IO_Flow_Trace_Based.h"
#include "../ssd/ReplayPhase.h"
#include "../ssd/InitialMappingAudit.h"
#include "../ssd/RetentionClock.h"
#include "../ssd/MigrationController.h"
#include "../ssd/MigrationPolicy.h"
#include "../ssd/GC_and_WL_Unit_Base.h"
#include "../ssd/NVMe_Page_Segments.h"
#include "../exec/Device_Parameter_Set.h"
#include <numeric>
#include <sstream>
#include <stdexcept>
#include "../utils/StringTools.h"
#include "ASCII_Trace_Definition.h"
#include "../utils/DistributionTypes.h"
#include <cerrno>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <limits>

namespace Host_Components
{
namespace {
constexpr int PhaseTraceEnd = 1;
}
IO_Flow_Trace_Based::IO_Flow_Trace_Based(const sim_object_id_type &name, uint16_t flow_id, LHA_type start_lsa_on_device, LHA_type end_lsa_on_device, uint16_t io_queue_id,
										 uint16_t nvme_submission_queue_size, uint16_t nvme_completion_queue_size, IO_Flow_Priority_Class::Priority priority_class, double initial_occupancy_ratio,
										 std::string trace_file_path, Trace_Time_Unit time_unit, unsigned int total_replay_count, unsigned int percentage_to_be_simulated,
										 HostInterface_Types SSD_device_type, PCIe_Root_Complex *pcie_root_complex, SATA_HBA *sata_hba,
										 bool enabled_logging, sim_time_type logging_period, std::string logging_file_path,
										 long double timestamp_compression_factor, bool phased_readonly) : IO_Flow_Base(name, flow_id, start_lsa_on_device, end_lsa_on_device, io_queue_id, nvme_submission_queue_size, nvme_completion_queue_size, priority_class, 0, initial_occupancy_ratio, 0, SSD_device_type, pcie_root_complex, sata_hba, enabled_logging, logging_period, logging_file_path),
																															  trace_file_path(trace_file_path), time_unit(time_unit), total_replay_no(total_replay_count), percentage_to_be_simulated(percentage_to_be_simulated),
																								  replay_counter(1), total_requests_in_file(0), time_offset(0), phased_readonly(phased_readonly),
		initial_readonly(readtoll::initial_readonly_enabled())
{
	this->timestamp_compression_factor = timestamp_compression_factor;
	if (initial_readonly && !readtoll::initial_mapping_audit_enabled() && !readtoll::readonly_phased_enabled())
		throw std::invalid_argument("READTOLL_INITIAL_READONLY requires READTOLL_READONLY_PHASED=1");
	if (phased_readonly && !readtoll::initial_mapping_audit_enabled() && ((total_replay_no != 5 && !(initial_readonly && readtoll::first_round_writes_enabled() && total_replay_no >= 2 && total_replay_no <= 10)) || percentage_to_be_simulated != 100)) {
		throw std::invalid_argument("READTOLL_READONLY_PHASED requires five complete replays or 2-10 direct mixed-first replays");
	}
	if (!std::isfinite(timestamp_compression_factor) || timestamp_compression_factor <= 0.0) {
		PRINT_ERROR("Timestamp_Compression_Factor must be finite and greater than zero")
	}
	if (total_replay_no == 0) {
		PRINT_ERROR("Relay_Count must be at least 1")
	}
	if (total_replay_no > 1 && percentage_to_be_simulated != 100) {
		PRINT_ERROR("Repeated traces require Percentage_To_Be_Executed=100")
	}
	if (percentage_to_be_simulated > 100)
	{
		percentage_to_be_simulated = 100;
		PRINT_MESSAGE("Bad value for percentage of trace file! It is set to 100 % ");
	}
}

IO_Flow_Trace_Based::~IO_Flow_Trace_Based()
{
}

long double IO_Flow_Trace_Based::Parse_trace_timestamp(const std::string& timestamp) const
{
	// Never parse or divide through an integer. Long double also preserves large
	// integer nanosecond timestamps before scaling on the supported platform.
	char* end = nullptr;
	errno = 0;
	const long double original = std::strtold(timestamp.c_str(), &end);
	if (end == timestamp.c_str() || errno == ERANGE || !std::isfinite(original) || original < 0.0L) {
		PRINT_ERROR("Invalid nonnegative trace timestamp: " << timestamp)
	}
	while (*end && std::isspace(static_cast<unsigned char>(*end))) ++end;
	if (*end) {
		PRINT_ERROR("Invalid trace timestamp suffix: " << timestamp)
	}
	return original;
}

long double IO_Flow_Trace_Based::Scale_timestamp_ns(long double timestamp) const
{
	// One floating-point division after combining the unscaled replay offset
	// and timestamp avoids repeated rounding of a fractional round duration.
	long double scaled_ns;
	if (time_unit == Trace_Time_Unit::MICROSECOND) {
		scaled_ns = timestamp <= std::numeric_limits<long double>::max() / 1000.0L
			? (timestamp * 1000.0L) / timestamp_compression_factor
			: (timestamp / timestamp_compression_factor) * 1000.0L;
	} else if (time_unit == Trace_Time_Unit::PICOSECOND) {
		scaled_ns = timestamp_compression_factor <= std::numeric_limits<long double>::max() / 1000.0L
			? timestamp / (timestamp_compression_factor * 1000.0L)
			: (timestamp / timestamp_compression_factor) / 1000.0L;
	} else {
		scaled_ns = timestamp / timestamp_compression_factor;
	}
	if (!std::isfinite(scaled_ns) || scaled_ns >= static_cast<long double>(std::numeric_limits<sim_time_type>::max())) {
		PRINT_ERROR("Compressed trace timestamp exceeds the simulation clock: " << timestamp)
	}
	return scaled_ns;
}

sim_time_type IO_Flow_Trace_Based::Trace_arrival_time(const std::string& timestamp) const
{
	const long double arrival_ns = Scale_timestamp_ns(time_offset + Parse_trace_timestamp(timestamp));
	// The event engine has integer nanosecond resolution. Quantize only the final
	// absolute timestamp; equal-time requests remain separate real requests.
	return static_cast<sim_time_type>(arrival_ns);
}

Host_IO_Request *IO_Flow_Trace_Based::Generate_next_request()
{
	if (current_trace_line.size() == 0 || STAT_generated_request_count >= total_requests_to_be_generated)
	{
		return NULL;
	}

	if (!Phase_includes_writes() && current_trace_line[ASCIITraceTypeColumn] == ASCIITraceWriteCode) return NULL;

	Host_IO_Request *request = new Host_IO_Request;
	
	if (current_trace_line[ASCIITraceTypeColumn].compare(ASCIITraceWriteCode) == 0)
	{
		request->Type = Host_IO_Request_Type::WRITE;
		STAT_generated_write_request_count++;
	}
	else
	{
		request->Type = Host_IO_Request_Type::READ;
		STAT_generated_read_request_count++;
	}

	char *pEnd;
	request->LBA_count = std::strtoul(current_trace_line[ASCIITraceSizeColumn].c_str(), &pEnd, 0);

	request->Start_LBA = std::strtoull(current_trace_line[ASCIITraceAddressColumn].c_str(), &pEnd, 0);

	request->Arrival_time = Simulator->Time();
	STAT_generated_request_count++;

	return request;
}

void IO_Flow_Trace_Based::NVMe_consume_io_request(Completion_Queue_Entry *io_request)
{
	IO_Flow_Base::NVMe_consume_io_request(io_request);
	IO_Flow_Base::NVMe_update_and_submit_completion_queue_tail();
}

void IO_Flow_Trace_Based::SATA_consume_io_request(Host_IO_Request *io_request)
{
	IO_Flow_Base::SATA_consume_io_request(io_request);
}

void IO_Flow_Trace_Based::Start_simulation()
{
	if (readtoll::initial_mapping_audit_enabled()) {
		// Engine still initializes all other objects before honoring stop.
		Simulator->Stop_simulation();
		return;
	}
	IO_Flow_Base::Start_simulation();
	std::string trace_line;
	const auto previous_precision = std::cout.precision();
	std::cout << std::setprecision(std::numeric_limits<long double>::max_digits10)
		<< "TRACE_TIME_COMPRESSION flow=" << ID() << " factor=" << timestamp_compression_factor
		<< " formula=timestamp/factor event_resolution_ns=1" << std::endl;
	std::cout.precision(previous_precision);

	trace_file.open(trace_file_path, std::ios::in);
	if (!trace_file.is_open())
	{
		PRINT_ERROR("Error while opening input trace file: " << trace_file_path)
	}
	PRINT_MESSAGE("Investigating input trace file: " << trace_file_path);

	unsigned int reads_in_file = 0;
	long double last_request_arrival_time = 0.0L;
	while (std::getline(trace_file, trace_line))
	{
		if (phased_readonly && trace_line.find_first_not_of(" \t\r") == std::string::npos) continue;
		Utils::Helper_Functions::Remove_cr(trace_line);
		current_trace_line.clear();
		Utils::Helper_Functions::Tokenize(trace_line, ASCIILineDelimiter, current_trace_line);
		if (current_trace_line.size() != ASCIIItemsPerLine)
		{
			if (phased_readonly) throw std::invalid_argument("Invalid row in phased trace");
			break;
		}
		if (phased_readonly && (current_trace_line[ASCIITraceTypeColumn] != ASCIITraceWriteCode &&
			current_trace_line[ASCIITraceTypeColumn] != ASCIITraceReadCode)) {
			throw std::invalid_argument("Phased trace has an unknown operation");
		}
		if (phased_readonly && total_requests_in_file == std::numeric_limits<unsigned int>::max())
			throw std::overflow_error("Phased trace exceeds host request counter range");
		total_requests_in_file++;
		if (current_trace_line[ASCIITraceTypeColumn] != ASCIITraceWriteCode) ++reads_in_file;
		const long double prev_time = last_request_arrival_time;
		last_request_arrival_time = Parse_trace_timestamp(current_trace_line[ASCIITraceTimeColumn]);
		Scale_timestamp_ns(last_request_arrival_time); // Validate the compressed clock range in the prescan.
		if (last_request_arrival_time < prev_time)
		{
			PRINT_ERROR("Unexpected request arrival time: " << last_request_arrival_time << "\nMQSim expects request arrival times to be monotonically increasing in the input trace!")
		}
	}

	trace_file.close();
	replay_duration = last_request_arrival_time;
	PRINT_MESSAGE("Trace " << trace_file_path << " contains " << total_requests_in_file << " requests");

	if (phased_readonly) {
		phase_reads_in_trace = reads_in_file;
		const unsigned int first_round_writes = (!initial_readonly || readtoll::first_round_writes_enabled())
            ? total_requests_in_file - reads_in_file : 0;
		const uint64_t all_requests = uint64_t(total_replay_no) * reads_in_file + first_round_writes;
		if (!reads_in_file || all_requests > std::numeric_limits<unsigned int>::max())
			throw std::invalid_argument("Phased trace requires reads and a total within host request counter range");
		total_requests_to_be_generated = static_cast<unsigned int>(all_requests);
		if (initial_readonly) {
			Simulator->On_objects_started([this]() {
				readtoll::require_verified_initial_mapping();
				Begin_readonly_round();
			});
		} else {
			Begin_readonly_round();
		}
		return;
	}

	if (total_replay_no == 1)
	{
		total_requests_to_be_generated = (int)(((double)percentage_to_be_simulated / 100) * total_requests_in_file);
	}
	else
	{
		total_requests_to_be_generated = total_requests_in_file + reads_in_file * (total_replay_no - 1);
	}

	trace_lines_to_process = total_replay_no <= 1 ? total_requests_to_be_generated : uint64_t(total_requests_in_file) * total_replay_no;
	if (trace_lines_to_process == 0) return;
	trace_file.open(trace_file_path, std::ios::in);
	current_trace_line.clear();
	std::getline(trace_file, trace_line);
	Utils::Helper_Functions::Remove_cr(trace_line);
	Utils::Helper_Functions::Tokenize(trace_line, ASCIILineDelimiter, current_trace_line);
	Simulator->Register_sim_event(Trace_arrival_time(current_trace_line[ASCIITraceTimeColumn]), this);
}

unsigned IO_Flow_Trace_Based::Readonly_phase_number() const
{
	// A warm-up pass uses phase zero. An initialized device starts at phase one.
	return initial_readonly ? replay_counter : replay_counter - 1;
}

bool IO_Flow_Trace_Based::Phase_includes_writes() const
{
    const auto phase = Readonly_phase_number();
    return phase == 0 || (initial_readonly && phase == 1 && readtoll::first_round_writes_enabled());
}

sim_time_type IO_Flow_Trace_Based::Phase_arrival_time(long double trace_timestamp) const
{
	const auto offset_ns = static_cast<sim_time_type>(Scale_timestamp_ns(trace_timestamp));
	if (offset_ns > std::numeric_limits<sim_time_type>::max() - phase_start_ns)
		throw std::overflow_error("Phased replay exceeds the simulation clock");
	return phase_start_ns + offset_ns;
}

void IO_Flow_Trace_Based::Begin_readonly_round()
{
	phase_start_ns = Simulator->Time();
	phase_read_begin = STAT_host_read_response_times.size();
	phase_write_begin = STAT_serviced_write_request_count;
	phase_end_reached = false;
	trace_file.clear();
	trace_file.open(trace_file_path, std::ios::in);
	if (!trace_file) throw std::runtime_error("Cannot reopen phased trace: " + trace_file_path);

	readtoll::begin_readonly_phase(Readonly_phase_number(), total_replay_no);
	SSD_Components::GC_and_WL_Unit_Base::begin_retention_round(Phase_arrival_time(replay_duration));
	readtoll::set_migration_admission(true);
	Simulator->On_event_queue_drained([this]() { Finish_readonly_round(); });
	Schedule_next_phased_request();
}

void IO_Flow_Trace_Based::Schedule_next_phased_request()
{
	std::string line;
	while (std::getline(trace_file, line)) {
		if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
		Utils::Helper_Functions::Remove_cr(line);
		current_trace_line.clear();
		Utils::Helper_Functions::Tokenize(line, ASCIILineDelimiter, current_trace_line);
		if (current_trace_line.size() != ASCIIItemsPerLine)
			throw std::invalid_argument("Invalid row in phased trace");
		if (!Phase_includes_writes() && current_trace_line[ASCIITraceTypeColumn] == ASCIITraceWriteCode)
			continue;
		const auto timestamp = Parse_trace_timestamp(current_trace_line[ASCIITraceTimeColumn]);
		Simulator->Register_sim_event(Phase_arrival_time(timestamp), this);
		return;
	}
	if (!trace_file.eof() || trace_file.bad()) throw std::runtime_error("Failed while reading phased trace");
	trace_file.close();
	current_trace_line.clear();
	// A trailing filtered write still marks elapsed trace time. This event issues no I/O.
	Simulator->Register_sim_event(Phase_arrival_time(replay_duration), this, nullptr, PhaseTraceEnd);
}

void IO_Flow_Trace_Based::Finish_readonly_round()
{
	const unsigned int phase = Readonly_phase_number();
	const auto reads = STAT_host_read_response_times.size() - phase_read_begin;
	const auto writes = STAT_serviced_write_request_count - phase_write_begin;
	const auto expected_writes = Phase_includes_writes() ? total_requests_in_file - phase_reads_in_trace : 0;
	if (!phase_end_reached || !waiting_requests.empty() || !nvme_software_request_queue.empty() ||
		STAT_generated_read_request_count != STAT_serviced_read_request_count ||
		STAT_generated_write_request_count != STAT_serviced_write_request_count ||
		STAT_serviced_read_request_count != STAT_host_read_response_times.size() ||
		reads != phase_reads_in_trace || writes != expected_writes) {
		throw std::logic_error("Phased replay did not complete all expected host requests");
	}

	// Select within this round's completed reads. XML still sees the full sample multiset.
	auto first = STAT_host_read_response_times.begin() + phase_read_begin;
	auto last = STAT_host_read_response_times.end();
	const auto mean_ns = std::accumulate(first, last, 0.0L) / reads;
	auto p99 = first + (reads - reads / 100 - 1); // nearest rank ceil(0.99 * reads)
	std::nth_element(first, p99, last);
	std::ostringstream result;
	result << std::setprecision(std::numeric_limits<long double>::max_digits10)
		<< "READTOLL_RO_HOST," << phase << ',' << phase_start_ns << ',' << Simulator->Time()
		<< ',' << reads << ',' << writes << ',' << mean_ns / SIM_TIME_TO_MICROSECONDS_COEFF
		<< ',' << static_cast<long double>(*p99) / SIM_TIME_TO_MICROSECONDS_COEFF;
	std::cout << result.str() << std::endl;
	if (readtoll::aging_multiplier() != 1) {
		const auto end_ns = Simulator->Time();
		std::ostringstream clock;
		clock << std::setprecision(std::numeric_limits<double>::max_digits10)
		      << "READTOLL_AGING_CLOCK,phase=" << phase << ",start_ns=" << phase_start_ns << ",end_ns=" << end_ns
		      << ",start_bake_h=" << readtoll::elapsed_bake_hours(phase_start_ns)
		      << ",end_bake_h=" << readtoll::elapsed_bake_hours(end_ns);
		std::cout << clock.str() << std::endl;
	}
	Report_device_read_latency(phase);
	readtoll::report_readonly_phase(phase, total_replay_no);

	if (replay_counter < total_replay_no) {
		++replay_counter;
		Begin_readonly_round();
	}
}

void IO_Flow_Trace_Based::Report_device_read_latency(unsigned phase)
{
	// Each window drains before the next begins. The cumulative read count
	// at its start therefore separates the completed samples exactly.
	const auto window = NVMe_read_latency_since(phase_read_begin);
	std::ostringstream line;
	line << std::setprecision(std::numeric_limits<long double>::max_digits10)
		<< "READTOLL_DEVICE_READ_LATENCY," << phase << ',' << window.count << ','
		<< window.mean_us << ',' << window.p99_us << '\n';
	if (replay_counter == total_replay_no) {
		const auto pooled = NVMe_read_latency_since(0);
		line << "READTOLL_DEVICE_READ_LATENCY_ALL," << pooled.count << ','
			<< pooled.mean_us << ',' << pooled.p99_us << '\n';
	}
	std::cout << line.str();
}

void IO_Flow_Trace_Based::Validate_simulation_config()
{
}

void IO_Flow_Trace_Based::Execute_simulator_event(MQSimEngine::Sim_Event *event)
{
	if (phased_readonly && event->Type == PhaseTraceEnd) {
		// No new migration during the synthetic drain between two trace replays.
		// Commands already admitted finish on the ordinary NAND event path.
		readtoll::set_migration_admission(false);
		SSD_Components::GC_and_WL_Unit_Base::end_retention_arrivals();
		phase_end_reached = true;
		return;
	}
	Host_IO_Request *request = Generate_next_request();
	if (request != NULL)
	{
        if (readtoll::migration_policy().enabled()) {
			if (!initial_readonly || !phased_readonly ||
                (request->Type == Host_IO_Request_Type::WRITE && !Phase_includes_writes()))
                throw std::logic_error("Unexpected request in audited migration replay");
            // Preserve the input timestamps while processing page references.

			readtoll::submit_migration_metadata([this, request]() {
				readtoll::MigrationWindowWork work;
				auto& policy = readtoll::migration_policy();
				const auto raw = request->Start_LBA;
				const auto lba = SSD_Components::nvme_command_lba(uint32_t(raw), uint32_t(raw >> 32));
				const unsigned sectors = SSD_Components::nvme_command_sectors(request->LBA_count);
				SSD_Components::for_each_nvme_page(lba, sectors, start_lsa_on_device, end_lsa_on_device,
					Device_Parameter_Set::Flash_Parameters.Page_Capacity / SECTOR_SIZE_IN_BYTE,
					[&](LPA_type lpa, page_status_type, unsigned) {
                        if (request->Type == Host_IO_Request_Type::WRITE) {
                            policy.host_write(flow_id, lpa);
                            return;
                        }
						++work.page_refs;
						if (policy.host_read(flow_id, lpa, request->Arrival_time)) {
							++work.windows;
							work.scan_entries += policy.last_window_work();
						}
					});
				return work;
			}, [this, request]() {
				Submit_io_request(request);
				readtoll::request_migration_dispatch();
			});
		} else {
			Submit_io_request(request);
		}
	}

	if (phased_readonly) {
		if (!request) throw std::logic_error("Expected an eligible phased trace request");
		Schedule_next_phased_request();
		return;
	}

	++trace_lines_processed;
	if (trace_lines_processed < trace_lines_to_process)
	{
		std::string trace_line;
		if (std::getline(trace_file, trace_line))
		{
			Utils::Helper_Functions::Remove_cr(trace_line);
			current_trace_line.clear();
			Utils::Helper_Functions::Tokenize(trace_line, ASCIILineDelimiter, current_trace_line);
		}
		else
		{
			trace_file.close();
			trace_file.open(trace_file_path);
			replay_counter++;
			// Retain the fractional round duration, including a filtered final
			// write. Calculate from the round index rather than accumulating
			// floating-point additions or truncated simulator times.
			time_offset = static_cast<long double>(replay_counter - 1) * replay_duration;
			std::getline(trace_file, trace_line);
			Utils::Helper_Functions::Remove_cr(trace_line);
			current_trace_line.clear();
			Utils::Helper_Functions::Tokenize(trace_line, ASCIILineDelimiter, current_trace_line);
			PRINT_MESSAGE("* Replay round " << replay_counter << "of " << total_replay_no << " started  for" << ID())
		}
		Simulator->Register_sim_event(Trace_arrival_time(current_trace_line[ASCIITraceTimeColumn]), this);
	}
}

void IO_Flow_Trace_Based::Get_statistics(Utils::Workload_Statistics &stats, LPA_type (*Convert_host_logical_address_to_device_address)(LHA_type lha),
										 page_status_type (*Find_NVM_subunit_access_bitmap)(LHA_type lha))
{
	stats.Type = Utils::Workload_Type::TRACE_BASED;
	// Trace addresses are already supplied by the workload. FTL classifies locality after the scan.
	stats.generate_aligned_addresses = false;
	stats.alignment_value = 1;
	stats.Address_distribution_type = Utils::Address_Distribution_Type::RANDOM_UNIFORM;
	stats.Stream_id = io_queue_id - 1; //In MQSim, there is a simple relation between stream id and the io_queue_id of NVMe
	stats.Min_LHA = start_lsa_on_device;
	stats.Max_LHA = end_lsa_on_device;
	for (int i = 0; i < MAX_ARRIVAL_TIME_HISTOGRAM + 1; i++)
	{
		stats.Write_arrival_time.push_back(0);
		stats.Read_arrival_time.push_back(0);
	}
	for (int i = 0; i < MAX_REQSIZE_HISTOGRAM_ITEMS + 1; i++)
	{
		stats.Write_size_histogram.push_back(0);
		stats.Read_size_histogram.push_back(0);
	}
	stats.Total_generated_requests = 0;
	stats.Total_accessed_lbas = 0;

	std::ifstream trace_file_temp;
	trace_file_temp.open(trace_file_path, std::ios::in);
	if (!trace_file_temp.is_open())
	{
		PRINT_ERROR("Error while opening the input trace file!")
	}

	std::string trace_line;
	char *pEnd;
	sim_time_type last_request_arrival_time = 0;
	sim_time_type sum_inter_arrival = 0;
	uint64_t sum_request_size = 0;
	std::vector<std::string> line_splitted;
	const bool initial_experiment = initial_readonly || readtoll::initial_mapping_audit_enabled();
	const bool replay_addresses = readtoll::replay_address_prefill_enabled();
	const unsigned sectors_per_page = Device_Parameter_Set::Flash_Parameters.Page_Capacity / SECTOR_SIZE_IN_BYTE;
	if (replay_addresses && (SSD_device_type != HostInterface_Types::NVME || !sectors_per_page ||
		sectors_per_page > std::numeric_limits<page_status_type>::digits || end_lsa_on_device <= start_lsa_on_device))
		throw std::invalid_argument("Replay-address prefill requires a valid NVMe stream and page geometry");
	while (std::getline(trace_file_temp, trace_line))
	{
		if ((phased_readonly || initial_experiment) && trace_line.find_first_not_of(" \t\r") == std::string::npos) continue;
		Utils::Helper_Functions::Remove_cr(trace_line);
		line_splitted.clear();
		Utils::Helper_Functions::Tokenize(trace_line, ASCIILineDelimiter, line_splitted);
		if (line_splitted.size() != ASCIIItemsPerLine)
		{
			if (initial_experiment) throw std::invalid_argument("Invalid row in initial-mapping trace");
			break;
		}
		if (initial_experiment && line_splitted[ASCIITraceTypeColumn] != ASCIITraceReadCode &&
			line_splitted[ASCIITraceTypeColumn] != ASCIITraceWriteCode)
			throw std::invalid_argument("Unknown operation in initial-mapping trace");
		const sim_time_type prev_time = last_request_arrival_time;
		// Match the actual first-round event clock before deriving its intervals.
		last_request_arrival_time = static_cast<sim_time_type>(
			Scale_timestamp_ns(Parse_trace_timestamp(line_splitted[ASCIITraceTimeColumn])));
		if (last_request_arrival_time < prev_time)
		{
			PRINT_ERROR("Unexpected request arrival time: " << last_request_arrival_time << "\nMQSim expects request arrival times to be monotonic increasing in the input trace!")
		}
		sim_time_type diff = (last_request_arrival_time - prev_time) / 1000; // Histogram uses microseconds.
		sum_inter_arrival += last_request_arrival_time - prev_time;

		const uint32_t raw_count = std::strtoul(line_splitted[ASCIITraceSizeColumn].c_str(), &pEnd, 0);
		const unsigned LBA_count = replay_addresses ? SSD_Components::nvme_command_sectors(raw_count) : raw_count;
		sum_request_size += LBA_count;
		const LHA_type raw_lba = std::strtoull(line_splitted[ASCIITraceAddressColumn].c_str(), &pEnd, 0);
		const bool write = line_splitted[ASCIITraceTypeColumn] == ASCIITraceWriteCode;
		auto& pattern = write ? stats.Write_address_access_pattern : stats.Read_address_access_pattern;
		const auto& opposite = write ? stats.Read_address_access_pattern : stats.Write_address_access_pattern;
		const auto record = [&](LPA_type lpa, page_status_type bits, unsigned count) {
			auto& hist = pattern[lpa];
			hist.Access_count += count;
			hist.Accessed_sub_units |= bits;
			if (opposite.count(lpa)) stats.Write_read_shared_addresses.insert(lpa);
			stats.Total_accessed_lbas += count;
		};
		if (replay_addresses) {
			const auto lba = SSD_Components::nvme_command_lba(uint32_t(raw_lba), uint32_t(raw_lba >> 32));
			SSD_Components::for_each_nvme_page(lba, LBA_count, start_lsa_on_device, end_lsa_on_device,
				sectors_per_page, record);
		} else {
			// Use the trace sector count directly for the default prefill mapping.
			const auto span = end_lsa_on_device - start_lsa_on_device;
			auto lsa = start_lsa_on_device + (raw_lba <= span ? raw_lba : raw_lba % span);
			for (unsigned i = 0; i < LBA_count; ++i) {
				record(Convert_host_logical_address_to_device_address(lsa), Find_NVM_subunit_access_bitmap(lsa), 1);
				if (++lsa > end_lsa_on_device) lsa = start_lsa_on_device;
			}
		}

		//Request size statistics
		if (line_splitted[ASCIITraceTypeColumn].compare(ASCIITraceWriteCode) == 0)
		{
			if (diff < MAX_ARRIVAL_TIME_HISTOGRAM)
			{
				stats.Write_arrival_time[diff]++;
			}
			else
			{
				stats.Write_arrival_time[MAX_ARRIVAL_TIME_HISTOGRAM]++;
			}

			if (LBA_count < MAX_REQSIZE_HISTOGRAM_ITEMS)
			{
				stats.Write_size_histogram[LBA_count]++;
			}
			else
			{
				stats.Write_size_histogram[MAX_REQSIZE_HISTOGRAM_ITEMS]++;
			}
		}
		else
		{
			if (diff < MAX_ARRIVAL_TIME_HISTOGRAM)
			{
				stats.Read_arrival_time[diff]++;
			}
			else
			{
				stats.Read_arrival_time[MAX_ARRIVAL_TIME_HISTOGRAM]++;
			}

			if (LBA_count < MAX_REQSIZE_HISTOGRAM_ITEMS)
			{
				stats.Read_size_histogram[LBA_count]++;
			}
			else
			{
				stats.Read_size_histogram[(unsigned int)MAX_REQSIZE_HISTOGRAM_ITEMS]++;
			}
		}
		stats.Total_generated_requests++;
	}
	trace_file_temp.close();
	if (initial_experiment && !stats.Total_generated_requests) throw std::invalid_argument("Empty initial-mapping trace");
	stats.Average_request_size_sector = (unsigned int)(sum_request_size / stats.Total_generated_requests);
	// Keep the preconditioning divisor positive without changing arrival times.
	stats.Average_inter_arrival_time_nano_sec = std::max(sim_time_type(1),
		static_cast<sim_time_type>(sum_inter_arrival / stats.Total_generated_requests));

	stats.Initial_occupancy_ratio = initial_occupancy_ratio;
	stats.Replay_no = total_replay_no;
}
} // namespace Host_Components
