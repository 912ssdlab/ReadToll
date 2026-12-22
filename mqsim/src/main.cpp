#include <iostream>
#include <fstream>
#include <ctime>
#include <string>
#include <cstring>
#include <cmath>
#include <iomanip>
#include "ssd/SSD_Defs.h"
#include "ssd/InitialMappingAudit.h"
#include "ssd/Stats.h"
#include "exec/Execution_Parameter_Set.h"
#include "exec/SSD_Device.h"
#include "exec/Host_System.h"
#include "utils/rapidxml/rapidxml.hpp"
#include "utils/DistributionTypes.h"

using namespace std;


void command_line_args(char* argv[], string& input_file_path, string& workload_file_path)
{

	for (int arg_cntr = 1; arg_cntr < 5; arg_cntr++) {
		string arg = argv[arg_cntr];

		char file_path_switch[] = "-i";
		if (arg.compare(0, strlen(file_path_switch), file_path_switch) == 0) {
			input_file_path.assign(argv[++arg_cntr]);
			continue;
		}

		char workload_path_switch[] = "-w";
		if (arg.compare(0, strlen(workload_path_switch), workload_path_switch) == 0) {
			workload_file_path.assign(argv[++arg_cntr]);
			continue;
		}
	}
}

void read_configuration_parameters(const string ssd_config_file_path, Execution_Parameter_Set* exec_params)
{
	ifstream ssd_config_file;
	ssd_config_file.open(ssd_config_file_path.c_str());

	if (!ssd_config_file) {
		PRINT_MESSAGE("The specified SSD configuration file does not exist.")
		PRINT_MESSAGE("Using MQSim's default configuration.")
		PRINT_MESSAGE("Writing the default configuration parameters to the expected configuration file.")

		Utils::XmlWriter xmlwriter;
		string tmp;
		xmlwriter.Open(ssd_config_file_path.c_str());
		exec_params->XML_serialize(xmlwriter);
		xmlwriter.Close();
		PRINT_MESSAGE("[====================] Done!\n")
	} else {
		//Read input workload parameters
		string line((std::istreambuf_iterator<char>(ssd_config_file)),
			std::istreambuf_iterator<char>());
		ssd_config_file >> line;
		
		if (line.compare("USE_INTERNAL_PARAMS") != 0) {
			rapidxml::xml_document<> doc;    // character type defaults to char
			char* temp_string = new char[line.length() + 1];
			strcpy(temp_string, line.c_str());
			doc.parse<0>(temp_string);
			rapidxml::xml_node<> *mqsim_config = doc.first_node("Execution_Parameter_Set");
			if (mqsim_config != NULL) {
				exec_params = new Execution_Parameter_Set;
				exec_params->XML_deserialize(mqsim_config);
			} else {
				PRINT_MESSAGE("Error in the SSD configuration file!")
				PRINT_MESSAGE("Using MQSim's default configuration.")
			}
		} else {
			PRINT_MESSAGE("Using MQSim's default configuration.");
			PRINT_MESSAGE("Writing the default configuration parameters to the expected configuration file.");

			Utils::XmlWriter xmlwriter;
			string tmp;
			xmlwriter.Open(ssd_config_file_path.c_str());
			exec_params->XML_serialize(xmlwriter);
			xmlwriter.Close();
			PRINT_MESSAGE("[====================] Done!\n")
		}
	}

	ssd_config_file.close();
}

std::vector<std::vector<IO_Flow_Parameter_Set*>*>* read_workload_definitions(const string workload_defs_file_path)
{
	std::vector<std::vector<IO_Flow_Parameter_Set*>*>* io_scenarios = new std::vector<std::vector<IO_Flow_Parameter_Set*>*>;

	ifstream workload_defs_file;
	workload_defs_file.open(workload_defs_file_path.c_str());
	bool use_default_workloads = true;
	if (!workload_defs_file) {
		PRINT_MESSAGE("The specified workload definition file does not exist!");
		PRINT_MESSAGE("Using MQSim's default workload definitions.");
		PRINT_MESSAGE("Writing the default workload definitions to the expected workload definition file.");
		PRINT_MESSAGE("[====================] Done!\n");
	} else {
		string line((std::istreambuf_iterator<char>(workload_defs_file)), std::istreambuf_iterator<char>());
		if (line.compare("USE_INTERNAL_PARAMS") != 0) {
			rapidxml::xml_document<> doc;
			// character type defaults to char
			char* temp_string = new char[line.length() + 1];
			strcpy(temp_string, line.c_str());
			doc.parse<0>(temp_string);
			rapidxml::xml_node<> *mqsim_io_scenarios = doc.first_node("MQSim_IO_Scenarios");
			if (mqsim_io_scenarios != NULL) {
				for (auto xml_io_scenario = mqsim_io_scenarios->first_node("IO_Scenario"); xml_io_scenario; xml_io_scenario = xml_io_scenario->next_sibling("IO_Scenario")) {
					std::vector<IO_Flow_Parameter_Set*>* scenario_definition = new std::vector<IO_Flow_Parameter_Set*>;
					for (auto flow_def = xml_io_scenario->first_node(); flow_def; flow_def = flow_def->next_sibling()) {
						IO_Flow_Parameter_Set* flow;
						if (strcmp(flow_def->name(), "IO_Flow_Parameter_Set_Synthetic") == 0) {
							flow = new IO_Flow_Parameter_Set_Synthetic;
							((IO_Flow_Parameter_Set_Synthetic*)flow)->XML_deserialize(flow_def);
						} else if (strcmp(flow_def->name(), "IO_Flow_Parameter_Set_Trace_Based") == 0) {
							flow = new IO_Flow_Parameter_Set_Trace_Based;
							((IO_Flow_Parameter_Set_Trace_Based*)flow)->XML_deserialize(flow_def);
						}
						scenario_definition->push_back(flow);
					}
					io_scenarios->push_back(scenario_definition);
					use_default_workloads = false;
				}
			} else {
				PRINT_MESSAGE("Error in the workload definition file!");
				PRINT_MESSAGE("Using MQSim's default workload definitions.");
				PRINT_MESSAGE("Writing the default workload definitions to the expected workload definition file.");
				PRINT_MESSAGE("[====================] Done!\n");
			}
		}
	}

	if (use_default_workloads) {
		std::vector<IO_Flow_Parameter_Set*>* scenario_definition = new std::vector<IO_Flow_Parameter_Set*>;
		IO_Flow_Parameter_Set_Synthetic* io_flow_1 = new IO_Flow_Parameter_Set_Synthetic;
		io_flow_1->Device_Level_Data_Caching_Mode = SSD_Components::Caching_Mode::WRITE_CACHE;
		io_flow_1->Type = Flow_Type::SYNTHETIC;
		io_flow_1->Priority_Class = IO_Flow_Priority_Class::HIGH;
		io_flow_1->Channel_No = 8;
		io_flow_1->Channel_IDs = new flash_channel_ID_type[8];
		io_flow_1->Channel_IDs[0] = 0; io_flow_1->Channel_IDs[1] = 1; io_flow_1->Channel_IDs[2] = 2; io_flow_1->Channel_IDs[3] = 3;
		io_flow_1->Channel_IDs[4] = 4; io_flow_1->Channel_IDs[5] = 5; io_flow_1->Channel_IDs[6] = 6; io_flow_1->Channel_IDs[7] = 7;
		io_flow_1->Chip_No = 4;
		io_flow_1->Chip_IDs = new flash_chip_ID_type[4];
		io_flow_1->Chip_IDs[0] = 0; io_flow_1->Chip_IDs[1] = 1; io_flow_1->Chip_IDs[2] = 2; io_flow_1->Chip_IDs[3] = 3;
		io_flow_1->Die_No = 2;
		io_flow_1->Die_IDs = new flash_die_ID_type[2];
		io_flow_1->Die_IDs[0] = 0; io_flow_1->Die_IDs[1] = 1;
		io_flow_1->Plane_No = 2;
		io_flow_1->Plane_IDs = new flash_plane_ID_type[2];
		io_flow_1->Plane_IDs[0] = 0; io_flow_1->Plane_IDs[1] = 1;
		io_flow_1->Initial_Occupancy_Percentage = 50;
		io_flow_1->Working_Set_Percentage = 85;
		io_flow_1->Synthetic_Generator_Type = Utils::Request_Generator_Type::QUEUE_DEPTH;
		io_flow_1->Read_Percentage = 100;
		io_flow_1->Address_Distribution = Utils::Address_Distribution_Type::RANDOM_UNIFORM;
		io_flow_1->Percentage_of_Hot_Region = 0;
		io_flow_1->Generated_Aligned_Addresses = true;
		io_flow_1->Address_Alignment_Unit = 16;
		io_flow_1->Request_Size_Distribution = Utils::Request_Size_Distribution_Type::FIXED;
		io_flow_1->Average_Request_Size = 8;
		io_flow_1->Variance_Request_Size = 0;
		io_flow_1->Seed = 12344;
		io_flow_1->Average_No_of_Reqs_in_Queue = 2;
		io_flow_1->Bandwidth = 262144;
		io_flow_1->Stop_Time = 1000000000;
		io_flow_1->Total_Requests_To_Generate = 0;
		scenario_definition->push_back(io_flow_1);

		IO_Flow_Parameter_Set_Synthetic* io_flow_2 = new IO_Flow_Parameter_Set_Synthetic;
		io_flow_2->Device_Level_Data_Caching_Mode = SSD_Components::Caching_Mode::WRITE_CACHE;
		io_flow_2->Type = Flow_Type::SYNTHETIC;
		io_flow_2->Priority_Class = IO_Flow_Priority_Class::HIGH;
		io_flow_2->Channel_No = 8;
		io_flow_2->Channel_IDs = new flash_channel_ID_type[8];
		io_flow_2->Channel_IDs[0] = 0; io_flow_2->Channel_IDs[1] = 1; io_flow_2->Channel_IDs[2] = 2; io_flow_2->Channel_IDs[3] = 3;
		io_flow_2->Channel_IDs[4] = 4; io_flow_2->Channel_IDs[5] = 5; io_flow_2->Channel_IDs[6] = 6; io_flow_2->Channel_IDs[7] = 7;
		io_flow_2->Chip_No = 4;
		io_flow_2->Chip_IDs = new flash_chip_ID_type[4];
		io_flow_2->Chip_IDs[0] = 0; io_flow_2->Chip_IDs[1] = 1; io_flow_2->Chip_IDs[2] = 2; io_flow_2->Chip_IDs[3] = 3;
		io_flow_2->Die_No = 2;
		io_flow_2->Die_IDs = new flash_die_ID_type[2];
		io_flow_2->Die_IDs[0] = 0; io_flow_2->Die_IDs[1] = 1;
		io_flow_2->Plane_No = 2;
		io_flow_2->Plane_IDs = new flash_plane_ID_type[2];
		io_flow_2->Plane_IDs[0] = 0; io_flow_2->Plane_IDs[1] = 1;
		io_flow_2->Initial_Occupancy_Percentage = 50;
		io_flow_2->Working_Set_Percentage = 85;
		io_flow_2->Synthetic_Generator_Type = Utils::Request_Generator_Type::QUEUE_DEPTH;
		io_flow_2->Read_Percentage = 100;
		io_flow_2->Address_Distribution = Utils::Address_Distribution_Type::RANDOM_UNIFORM;
		io_flow_2->Percentage_of_Hot_Region = 0;
		io_flow_2->Generated_Aligned_Addresses = true;
		io_flow_2->Address_Alignment_Unit = 16;
		io_flow_2->Request_Size_Distribution = Utils::Request_Size_Distribution_Type::FIXED;
		io_flow_2->Average_Request_Size = 8;
		io_flow_2->Variance_Request_Size = 0;
		io_flow_2->Seed = 6533;
		io_flow_2->Average_No_of_Reqs_in_Queue = 2;
		io_flow_2->Bandwidth = 131072;
		io_flow_2->Stop_Time = 1000000000;
		io_flow_2->Total_Requests_To_Generate = 0;
		scenario_definition->push_back(io_flow_2);

		io_scenarios->push_back(scenario_definition);

		PRINT_MESSAGE("Writing default workload parameters to the expected input file.")

		Utils::XmlWriter xmlwriter;
		string tmp;
		xmlwriter.Open(workload_defs_file_path.c_str());
		tmp = "MQSim_IO_Scenarios";
		xmlwriter.Write_open_tag(tmp);
		tmp = "IO_Scenario";
		xmlwriter.Write_open_tag(tmp);

		io_flow_1->XML_serialize(xmlwriter);
		io_flow_2->XML_serialize(xmlwriter);

		xmlwriter.Write_close_tag();
		xmlwriter.Write_close_tag();
		xmlwriter.Close();
	}
	workload_defs_file.close();

	return io_scenarios;
}

std::string path_basename(const std::string& path)
{
	std::size_t slash_pos = path.find_last_of("/\\");
	if (slash_pos == std::string::npos) {
		return path;
	}
	return path.substr(slash_pos + 1);
}

std::string path_dirname_with_separator(const std::string& path)
{
	std::size_t slash_pos = path.find_last_of("/\\");
	if (slash_pos == std::string::npos) {
		return "";
	}
	return path.substr(0, slash_pos + 1);
}

std::string remove_extension(const std::string& filename)
{
	std::size_t dot_pos = filename.find_last_of(".");
	if (dot_pos == std::string::npos || dot_pos == 0) {
		return filename;
	}
	return filename.substr(0, dot_pos);
}

std::string sanitize_filename(std::string value)
{
	for (auto& ch : value) {
		if (!(ch >= '0' && ch <= '9') && !(ch >= 'A' && ch <= 'Z') && !(ch >= 'a' && ch <= 'z')
			&& ch != '_' && ch != '-' && ch != '+' && ch != '.') {
			ch = '_';
		}
	}
	return value;
}

std::string gc_policy_to_string(SSD_Components::GC_Block_Selection_Policy_Type policy)
{
	switch (policy) {
		case SSD_Components::GC_Block_Selection_Policy_Type::GREEDY:
			return "GREEDY";
		case SSD_Components::GC_Block_Selection_Policy_Type::RGA:
			return "RGA";
		case SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE:
			return "D_CHOICE";
		case SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE_GREEDY:
			return "D_CHOICE_GREEDY";
		case SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE_COST_BENEFIT:
			return "D_CHOICE_COST_BENEFIT";
		case SSD_Components::GC_Block_Selection_Policy_Type::RANDOM:
			return "RANDOM";
		case SSD_Components::GC_Block_Selection_Policy_Type::RANDOM_P:
			return "RANDOM_P";
		case SSD_Components::GC_Block_Selection_Policy_Type::RANDOM_PP:
			return "RANDOM_PP";
		case SSD_Components::GC_Block_Selection_Policy_Type::FIFO:
			return "FIFO";
		case SSD_Components::GC_Block_Selection_Policy_Type::COST_BENEFIT:
			return "COST_BENEFIT";
		case SSD_Components::GC_Block_Selection_Policy_Type::CCB:
			return "CCB";
		default:
			return "UNKNOWN_GC";
	}
}

std::string gc_age_mode_to_string(SSD_Components::GC_Age_Mode_Type mode)
{
	switch (mode) {
		case SSD_Components::GC_Age_Mode_Type::ALLOCATION: return "ALLOCATION";
		case SSD_Components::GC_Age_Mode_Type::CLOSE: return "CLOSE";
		case SSD_Components::GC_Age_Mode_Type::YOUNGEST_VALID: return "YOUNGEST_VALID";
		case SSD_Components::GC_Age_Mode_Type::LAST_INVALIDATION: return "LAST_INVALIDATION";
		default: return "UNKNOWN";
	}
}

void get_capacity_summary(const Device_Parameter_Set& params, uint64_t& user_capacity_bytes,
	uint64_t& physical_capacity_bytes, uint64_t& total_physical_blocks, uint64_t& reserved_blocks)
{
	uint64_t plane_count = (uint64_t)params.Flash_Channel_Count * params.Chip_No_Per_Channel *
		params.Flash_Parameters.Die_No_Per_Chip * params.Flash_Parameters.Plane_No_Per_Die;
	total_physical_blocks = plane_count * params.Flash_Parameters.Block_No_Per_Plane;
	uint64_t physical_pages = total_physical_blocks * params.Flash_Parameters.Page_No_Per_Block;
	uint64_t user_pages;
	if (params.Use_Fixed_User_Capacity_OP) {
		uint64_t user_blocks = plane_count * params.User_Blocks_Per_Plane;
		user_pages = user_blocks * params.Flash_Parameters.Page_No_Per_Block;
		reserved_blocks = total_physical_blocks - user_blocks;
	} else {
		user_pages = (uint64_t)((double)physical_pages * (1.0 - params.Overprovisioning_Ratio));
		reserved_blocks = total_physical_blocks -
			user_pages / params.Flash_Parameters.Page_No_Per_Block;
	}
	physical_capacity_bytes = physical_pages * params.Flash_Parameters.Page_Capacity;
	user_capacity_bytes = user_pages * params.Flash_Parameters.Page_Capacity;
}

void print_gc_op_configuration(const Device_Parameter_Set& params)
{
	uint64_t user_capacity_bytes, physical_capacity_bytes, total_physical_blocks, reserved_blocks;
	get_capacity_summary(params, user_capacity_bytes, physical_capacity_bytes, total_physical_blocks, reserved_blocks);
	double target = params.Use_Fixed_User_Capacity_OP ? params.Target_OP_Ratio : params.Actual_OP_Ratio;
	cout << std::setprecision(12)
		<< "GC_OP_CONFIGURATION"
		<< " configuration_id=" << params.Configuration_ID
		<< " policy=" << gc_policy_to_string(params.GC_Block_Selection_Policy)
		<< " target_op=" << target
		<< " actual_op=" << params.Actual_OP_Ratio
		<< " op_error=" << params.Actual_OP_Ratio - target
		<< " user_capacity_bytes=" << user_capacity_bytes
		<< " physical_capacity_bytes=" << physical_capacity_bytes
		<< " total_physical_blocks=" << total_physical_blocks
		<< " reserved_op_blocks=" << reserved_blocks
		<< " blocks_per_plane=" << params.Flash_Parameters.Block_No_Per_Plane
		<< " pages_per_block=" << params.Flash_Parameters.Page_No_Per_Block
		<< " d=" << params.GC_D_Choices
		<< " random_seed=" << params.GC_Random_Seed
		<< " age_mode=" << gc_age_mode_to_string(params.GC_Age_Mode)
		<< endl;
}

std::string workload_name_for_scenario(const std::vector<IO_Flow_Parameter_Set*>* scenario_definition, const std::string& workload_defs_file_path)
{
	std::string workload_name;
	unsigned int flow_index = 0;
	for (auto flow = scenario_definition->begin(); flow != scenario_definition->end(); flow++, flow_index++) {
		if (!workload_name.empty()) {
			workload_name += "+";
		}

		if ((*flow)->Type == Flow_Type::TRACE) {
			IO_Flow_Parameter_Set_Trace_Based* trace_flow = (IO_Flow_Parameter_Set_Trace_Based*)(*flow);
			workload_name += remove_extension(path_basename(trace_flow->File_Path));
		} else {
			workload_name += "synthetic_flow_" + std::to_string(flow_index);
		}
	}

	if (workload_name.empty()) {
		workload_name = remove_extension(path_basename(workload_defs_file_path));
	}
	return sanitize_filename(workload_name);
}

std::string build_output_file_path(const std::string& workload_defs_file_path, const std::vector<IO_Flow_Parameter_Set*>* scenario_definition,
	const Device_Parameter_Set& params)
{
	int op_percentage = (int)std::llround(params.Actual_OP_Ratio * 100.0);
	std::string op_label = op_percentage < 10 ? "0" + std::to_string(op_percentage) : std::to_string(op_percentage);
	std::string configuration_prefix = params.Configuration_ID.empty() || params.Configuration_ID == "LEGACY" ?
		"" : params.Configuration_ID + "_";
	std::string output_filename = configuration_prefix + gc_policy_to_string(params.GC_Block_Selection_Policy) +
		"_OP" + op_label + "_"
		+ workload_name_for_scenario(scenario_definition, workload_defs_file_path) + ".xml";
	return path_dirname_with_separator(workload_defs_file_path) + output_filename;
}

void collect_results(SSD_Device& ssd, Host_System& host, const Device_Parameter_Set& params, const char* output_file_path)
{
	Utils::XmlWriter xmlwriter;
	xmlwriter.Open(output_file_path);

	std::string tmp("MQSim_Results");
	xmlwriter.Write_open_tag(tmp);

	uint64_t user_capacity_bytes, physical_capacity_bytes, total_physical_blocks, reserved_blocks;
	get_capacity_summary(params, user_capacity_bytes, physical_capacity_bytes, total_physical_blocks, reserved_blocks);
	tmp = "Experiment_Configuration";
	xmlwriter.Write_open_tag(tmp);
	std::string attr = "Configuration_ID";
	std::string val = params.Configuration_ID;
	xmlwriter.Write_attribute_string(attr, val);
	attr = "GC_Policy"; val = gc_policy_to_string(params.GC_Block_Selection_Policy); xmlwriter.Write_attribute_string(attr, val);
	attr = "GC_Age_Mode"; val = gc_age_mode_to_string(params.GC_Age_Mode); xmlwriter.Write_attribute_string(attr, val);
	attr = "GC_D_Choices"; val = std::to_string(params.GC_D_Choices); xmlwriter.Write_attribute_string(attr, val);
	attr = "GC_Random_Seed"; val = std::to_string(params.GC_Random_Seed); xmlwriter.Write_attribute_string(attr, val);
	attr = "Read_Refresh_Threshold"; val = std::to_string(params.Read_Refresh_Threshold); xmlwriter.Write_attribute_string(attr, val);
	attr = "Target_OP_Ratio"; val = std::to_string(params.Target_OP_Ratio); xmlwriter.Write_attribute_string(attr, val);
	attr = "Actual_OP_Ratio"; val = std::to_string(params.Actual_OP_Ratio); xmlwriter.Write_attribute_string(attr, val);
	attr = "OP_Error"; val = std::to_string(params.Actual_OP_Ratio - params.Target_OP_Ratio); xmlwriter.Write_attribute_string(attr, val);
	attr = "User_Capacity_Bytes"; val = std::to_string(user_capacity_bytes); xmlwriter.Write_attribute_string(attr, val);
	attr = "Physical_Capacity_Bytes"; val = std::to_string(physical_capacity_bytes); xmlwriter.Write_attribute_string(attr, val);
	attr = "Total_Physical_Block_Count"; val = std::to_string(total_physical_blocks); xmlwriter.Write_attribute_string(attr, val);
	attr = "Reserved_OP_Block_Count"; val = std::to_string(reserved_blocks); xmlwriter.Write_attribute_string(attr, val);
	attr = "Pages_Per_Block"; val = std::to_string(params.Flash_Parameters.Page_No_Per_Block); xmlwriter.Write_attribute_string(attr, val);
	xmlwriter.Write_close_tag();
	
	host.Report_results_in_XML("", xmlwriter);
	ssd.Report_results_in_XML("", xmlwriter);

	xmlwriter.Write_close_tag();

	std::vector<Host_Components::IO_Flow_Base*> IO_flows = host.Get_io_flows();
	for (unsigned int stream_id = 0; stream_id < IO_flows.size(); stream_id++) {
		cout << "Flow " << IO_flows[stream_id]->ID() << " - total requests generated: " << IO_flows[stream_id]->Get_generated_request_count()
			<< " total requests serviced:" << IO_flows[stream_id]->Get_serviced_request_count() << endl;
		cout << "                   - device response time: " << IO_flows[stream_id]->Get_device_response_time() << " (us)"
			<< " end-to-end request delay:" << IO_flows[stream_id]->Get_end_to_end_request_delay() << " (us)" << endl;
		cout << "                   - P99 device response time: " << IO_flows[stream_id]->Get_p99_device_response_time() << " (us)"
			<< " slowest 5% average response time: " << IO_flows[stream_id]->Get_tail_5pct_avg_device_response_time() << " (us)"
			<< " slowest 0.1% average response time: " << IO_flows[stream_id]->Get_tail_01pct_avg_device_response_time() << " (us)"
			<< " slowest 1% average response time: " << IO_flows[stream_id]->Get_tail_1pct_avg_device_response_time() << " (us)" << endl;
	}
	const double average_gc_page_movements = SSD_Components::Stats::Total_gc_executions == 0 ? 0.0 :
		double(SSD_Components::Stats::Total_page_movements_for_gc) /
		double(SSD_Components::Stats::Total_gc_executions);
	cout << "GC statistics - executions: " << SSD_Components::Stats::Total_gc_executions
		<< " total page movements: " << SSD_Components::Stats::Total_page_movements_for_gc
		<< " average page movements per GC: " << average_gc_page_movements << endl;
}

void print_help()
{
	cout << "MQSim with ReadToll. Use run_readtoll.py for the five-pass trace replay." << endl <<
		"Standalone Usage:" << endl <<
		"./MQSim [-i path/to/config/file] [-w path/to/workload/file]" << endl;
}

int main(int argc, char* argv[])
{
	string ssd_config_file_path, workload_defs_file_path;
	if (argc != 5) {
		// MQSim expects 2 arguments: 1) the path to the SSD configuration definition file, and 2) the path to the workload definition file
		print_help();
		return 1;
	}

	command_line_args(argv, ssd_config_file_path, workload_defs_file_path);

	Execution_Parameter_Set* exec_params = new Execution_Parameter_Set;
	read_configuration_parameters(ssd_config_file_path, exec_params);
	exec_params->SSD_Device_Configuration.Finalize_OP_Configuration();
	try {
		exec_params->SSD_Device_Configuration.Load_READTOLL_Initial_Block_PE(ssd_config_file_path);
	} catch (const std::exception& error) {
		std::cerr << error.what() << std::endl;
		return 1;
	}
	print_gc_op_configuration(exec_params->SSD_Device_Configuration);
	std::vector<std::vector<IO_Flow_Parameter_Set*>*>* io_scenarios = read_workload_definitions(workload_defs_file_path);

	int cntr = 1;
	for (auto io_scen = io_scenarios->begin(); io_scen != io_scenarios->end(); io_scen++, cntr++) {
		time_t start_time = time(0);
		char* dt = ctime(&start_time);
		PRINT_MESSAGE("MQSim started at " << dt)
		PRINT_MESSAGE("******************************")
		PRINT_MESSAGE("Executing scenario " << cntr << " out of " << io_scenarios->size() << " .......")

		//The simulator should always be reset, before starting the actual simulation
		Simulator->Reset();

		exec_params->Host_Configuration.IO_Flow_Definitions.clear();
		for (auto io_flow_def = (*io_scen)->begin(); io_flow_def != (*io_scen)->end(); io_flow_def++) {
			exec_params->Host_Configuration.IO_Flow_Definitions.push_back(*io_flow_def);
		}

		SSD_Device ssd(&exec_params->SSD_Device_Configuration, &exec_params->Host_Configuration.IO_Flow_Definitions);//Create SSD_Device based on the specified parameters
		exec_params->Host_Configuration.Input_file_path = workload_defs_file_path.substr(0, workload_defs_file_path.find_last_of("."));//Create Host_System based on the specified parameters
		Host_System host(&exec_params->Host_Configuration, exec_params->SSD_Device_Configuration.Enabled_Preconditioning, ssd.Host_interface);
		host.Attach_ssd_device(&ssd);

		Simulator->Start_simulation();
		if (readtoll::initial_mapping_audit_enabled()) continue; // No requests or elapsed I/O time for XML latency statistics.

		time_t end_time = time(0);
		dt = ctime(&end_time);
		PRINT_MESSAGE("MQSim finished at " << dt)
		uint64_t duration = (uint64_t)difftime(end_time, start_time);
		PRINT_MESSAGE("Total simulation time: " << duration / 3600 << ":" << (duration % 3600) / 60 << ":" << ((duration % 3600) % 60))
		PRINT_MESSAGE("");

		std::string output_file_path = build_output_file_path(workload_defs_file_path, *io_scen,
			exec_params->SSD_Device_Configuration);
		PRINT_MESSAGE("Writing results to output file " << output_file_path << " .......");
		collect_results(ssd, host, exec_params->SSD_Device_Configuration, output_file_path.c_str());
	}
    cout << "Simulation complete." << endl;


	return 0;
}
