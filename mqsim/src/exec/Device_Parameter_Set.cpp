#include "Device_Parameter_Set.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <iomanip>
#include <sstream>



int Device_Parameter_Set::Seed = 123;//Seed for random number generation (used in device's random number generators)
bool Device_Parameter_Set::Enabled_Preconditioning = false;
unsigned Device_Parameter_Set::ReadTollInitialPE = 0;
std::vector<unsigned> Device_Parameter_Set::ReadTollInitialBlockPE;
double Device_Parameter_Set::ReadTollInitialBakeHours = 0;
double Device_Parameter_Set::ReadTollReferenceBlockRBER = 0;
const char Device_Parameter_Set::ReadTollLDPCTimingMode[] = "progressive";
NVM::NVM_Type Device_Parameter_Set::Memory_Type = NVM::NVM_Type::FLASH;
HostInterface_Types Device_Parameter_Set::HostInterface_Type = HostInterface_Types::NVME;
uint16_t Device_Parameter_Set::IO_Queue_Depth = 1024;//For NVMe, it determines the size of the submission/completion queues; for SATA, it determines the size of NCQ_Control_Structure
uint16_t Device_Parameter_Set::Queue_Fetch_Size = 512;//Used in NVMe host interface
SSD_Components::Caching_Mechanism Device_Parameter_Set::Caching_Mechanism = SSD_Components::Caching_Mechanism::ADVANCED;
SSD_Components::Cache_Sharing_Mode Device_Parameter_Set::Data_Cache_Sharing_Mode = SSD_Components::Cache_Sharing_Mode::SHARED;//Data cache sharing among concurrently running I/O flows, if NVMe host interface is used
unsigned int Device_Parameter_Set::Data_Cache_Capacity = 1024 * 1024 * 512;//Data cache capacity in bytes
unsigned int Device_Parameter_Set::Data_Cache_DRAM_Row_Size = 8192;//The row size of DRAM in the data cache, the unit is bytes
unsigned int Device_Parameter_Set::Data_Cache_DRAM_Data_Rate = 800;//Data access rate to access DRAM in the data cache, the unit is MT/s
unsigned int Device_Parameter_Set::Data_Cache_DRAM_Data_Busrt_Size = 4;//The number of bytes that are transferred in one burst (it depends on the number of DRAM chips)
sim_time_type Device_Parameter_Set::Data_Cache_DRAM_tRCD = 13;//tRCD parameter to access DRAM in the data cache, the unit is nano-seconds
sim_time_type Device_Parameter_Set::Data_Cache_DRAM_tCL = 13;//tCL parameter to access DRAM in the data cache, the unit is nano-seconds
sim_time_type Device_Parameter_Set::Data_Cache_DRAM_tRP = 13;//tRP parameter to access DRAM in the data cache, the unit is nano-seconds
SSD_Components::Flash_Address_Mapping_Type Device_Parameter_Set::Address_Mapping = SSD_Components::Flash_Address_Mapping_Type::PAGE_LEVEL;
bool Device_Parameter_Set::Ideal_Mapping_Table = false;//If mapping is ideal, then all the mapping entries are found in the DRAM and there is no need to read mapping entries from flash
unsigned int Device_Parameter_Set::CMT_Capacity = 2 * 1024 * 1024;//Size of SRAM/DRAM space that is used to cache address mapping table in bytes
SSD_Components::CMT_Sharing_Mode Device_Parameter_Set::CMT_Sharing_Mode = SSD_Components::CMT_Sharing_Mode::SHARED;//How the entire CMT space is shared among concurrently running flows
SSD_Components::Flash_Plane_Allocation_Scheme_Type Device_Parameter_Set::Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::CWDP;
SSD_Components::Flash_Scheduling_Type Device_Parameter_Set::Transaction_Scheduling_Policy = SSD_Components::Flash_Scheduling_Type::OUT_OF_ORDER;
std::string Device_Parameter_Set::Configuration_ID = "LEGACY";
bool Device_Parameter_Set::Use_Fixed_User_Capacity_OP = false;
double Device_Parameter_Set::Target_OP_Ratio = 0.0;
double Device_Parameter_Set::Actual_OP_Ratio = 0.0;
unsigned int Device_Parameter_Set::User_Blocks_Per_Plane = 0;
double Device_Parameter_Set::Overprovisioning_Ratio = 0.07;//The ratio of spare space with respect to the whole available storage space of SSD
double Device_Parameter_Set::GC_Exec_Threshold = 0.05;//The threshold for the ratio of free pages that used to trigger GC
SSD_Components::GC_Block_Selection_Policy_Type Device_Parameter_Set::GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::RGA;
SSD_Components::GC_Age_Mode_Type Device_Parameter_Set::GC_Age_Mode = SSD_Components::GC_Age_Mode_Type::CLOSE;
unsigned int Device_Parameter_Set::GC_D_Choices = 4;
unsigned int Device_Parameter_Set::GC_Random_Seed = 42;
bool Device_Parameter_Set::GC_Debug_Logging = false;
unsigned int Device_Parameter_Set::Read_Refresh_Threshold = 25000;
uint64_t Device_Parameter_Set::ReadReference = 25000;
SSD_Components::Clearing_Model_Parameters Device_Parameter_Set::ErrorStateModel;
SSD_Components::ECC_Retry_Parameters Device_Parameter_Set::ECCRetry;
bool Device_Parameter_Set::Use_Copyback_for_GC = false;
bool Device_Parameter_Set::Preemptible_GC_Enabled = true;
double Device_Parameter_Set::GC_Hard_Threshold = 0.005;//The hard gc execution threshold, used to stop preemptible gc execution
bool Device_Parameter_Set::Dynamic_Wearleveling_Enabled = true;
bool Device_Parameter_Set::Static_Wearleveling_Enabled = true;
unsigned int Device_Parameter_Set::Static_Wearleveling_Threshold = 100;
sim_time_type Device_Parameter_Set::Preferred_suspend_erase_time_for_read = 700000;//in nano-seconds
sim_time_type Device_Parameter_Set::Preferred_suspend_erase_time_for_write = 700000;//in nano-seconds
sim_time_type Device_Parameter_Set::Preferred_suspend_write_time_for_read = 100000;//in nano-seconds
unsigned int Device_Parameter_Set::Flash_Channel_Count = 8;
unsigned int Device_Parameter_Set::Flash_Channel_Width = 1;//Channel width in byte
unsigned int Device_Parameter_Set::Channel_Transfer_Rate = 300;//MT/s
unsigned int Device_Parameter_Set::Chip_No_Per_Channel = 4;
SSD_Components::ONFI_Protocol Device_Parameter_Set::Flash_Comm_Protocol = SSD_Components::ONFI_Protocol::NVDDR2;
Flash_Parameter_Set Device_Parameter_Set::Flash_Parameters;

namespace {
    std::string initial_block_pe_file;
    unsigned initial_pe_base_blocks_per_plane = 0;
    bool read_reference_seen = false, read_threshold_seen = false;
    uint64_t configured_read_reference = 25000;
    bool clearing_residual_seen = false, clearing_reduction_seen = false;
    double configured_clearing_reduction = 0.10;
    uint64_t Read_threshold_integer(const char* text) {
        const std::string value(text);
        if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos)
            throw std::invalid_argument("Read_Refresh_Threshold must be an unsigned integer");
        const uint64_t number = std::stoull(value);
        if (number > std::numeric_limits<unsigned int>::max())
            throw std::invalid_argument("Read_Refresh_Threshold exceeds unsigned integer range");
        return number;
    }
    uint64_t Read_positive_integer(const char* text, const char* name) {
        const std::string value(text);
        if (value.empty() || value.find_first_not_of("0123456789") != std::string::npos)
            throw std::invalid_argument(std::string(name) + " must be a positive integer");
        const uint64_t number = std::stoull(value);
        if (number == 0) throw std::invalid_argument(std::string(name) + " must be positive");
        return number;
    }
    double Read_model_double(const char* text, const char* name) {
        size_t used = 0;
        const std::string value(text);
        const double number = std::stod(value, &used);
        if (used != value.size() || !std::isfinite(number))
            throw std::invalid_argument(std::string(name) + " must be a finite number");
        return number;
    }
    std::string Model_double(double value) {
        std::ostringstream stream;
        stream << std::setprecision(17) << value;
        return stream.str();
    }
    std::vector<unsigned int> Read_page_to_wl_map(const char* text) {
        const std::string value(text);
        std::vector<unsigned int> result;
        if (value.empty()) return result; // Empty selects the supported native SLC/MLC mapping.
        std::istringstream stream(value);
        std::string token;
        while (std::getline(stream, token, ',')) {
            const size_t first = token.find_first_not_of(" \t\r\n");
            const size_t last = token.find_last_not_of(" \t\r\n");
            if (first == std::string::npos)
                throw std::invalid_argument("PAGE_TO_WL_MAP requires comma-separated non-negative WL identifiers");
            token = token.substr(first, last - first + 1);
            if (token.find_first_not_of("0123456789") != std::string::npos)
                throw std::invalid_argument("PAGE_TO_WL_MAP requires comma-separated non-negative WL identifiers");
            const uint64_t id = std::stoull(token);
            if (id > std::numeric_limits<unsigned int>::max())
                throw std::invalid_argument("PAGE_TO_WL_MAP identifier exceeds unsigned integer range");
            result.push_back(static_cast<unsigned int>(id));
        }
        if (value.back() == ',')
            throw std::invalid_argument("PAGE_TO_WL_MAP cannot end with an empty identifier");
        return result;
    }
    std::string Model_page_to_wl_map(const std::vector<unsigned int>& mapping) {
        std::ostringstream stream;
        for (size_t page = 0; page < mapping.size(); ++page) {
            if (page != 0) stream << ',';
            stream << mapping[page];
        }
        return stream.str();
    }
}

void Device_Parameter_Set::XML_serialize(Utils::XmlWriter& xmlwriter)
{
	std::string tmp;
	tmp = "Device_Parameter_Set";
	xmlwriter.Write_open_tag(tmp);

	std::string attr = "Seed";
	std::string val = std::to_string(Seed);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Enabled_Preconditioning";
	val = (Enabled_Preconditioning ? "true" : "false");
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Memory_Type";
	(void)val;
	switch (Memory_Type) {
		case NVM::NVM_Type::FLASH:
			val = "FLASH";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "HostInterface_Type";
	(void)val;
	switch (HostInterface_Type) {
		case HostInterface_Types::NVME:
			val = "NVME";
			break;
		case HostInterface_Types::SATA:
			val = "SATA";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "IO_Queue_Depth";
	val = std::to_string(IO_Queue_Depth);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Queue_Fetch_Size";
	val = std::to_string(Queue_Fetch_Size);
	xmlwriter.Write_attribute_string(attr, val);


	attr = "Caching_Mechanism";
	switch (Caching_Mechanism) {
		case SSD_Components::Caching_Mechanism::SIMPLE:
			val = "SIMPLE";
			break;
		case SSD_Components::Caching_Mechanism::ADVANCED:
			val = "ADVANCED";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Data_Cache_Sharing_Mode";
	switch (Data_Cache_Sharing_Mode) {
		case SSD_Components::Cache_Sharing_Mode::SHARED:
			val = "SHARED";
			break;
		case SSD_Components::Cache_Sharing_Mode::EQUAL_PARTITIONING:
			val = "EQUAL_PARTITIONING";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Data_Cache_Capacity";
	val = std::to_string(Data_Cache_Capacity);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Data_Cache_DRAM_Row_Size";
	val = std::to_string(Data_Cache_DRAM_Row_Size);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Data_Cache_DRAM_Data_Rate";
	val = std::to_string(Data_Cache_DRAM_Data_Rate);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Data_Cache_DRAM_Data_Busrt_Size";
	val = std::to_string(Data_Cache_DRAM_Data_Busrt_Size);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Data_Cache_DRAM_tRCD";
	val = std::to_string(Data_Cache_DRAM_tRCD);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Data_Cache_DRAM_tCL";
	val = std::to_string(Data_Cache_DRAM_tCL);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Data_Cache_DRAM_tRP";
	val = std::to_string(Data_Cache_DRAM_tRP);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Address_Mapping";
	switch (Address_Mapping) {
		case SSD_Components::Flash_Address_Mapping_Type::PAGE_LEVEL:
			val = "PAGE_LEVEL";
			break;
		case SSD_Components::Flash_Address_Mapping_Type::HYBRID:
			val = "HYBRID";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Ideal_Mapping_Table";
	val = (Use_Copyback_for_GC ? "true" : "false");
	xmlwriter.Write_attribute_string(attr, val);
	
	attr = "CMT_Capacity";
	val = std::to_string(CMT_Capacity);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "CMT_Sharing_Mode";
	switch (CMT_Sharing_Mode) {
		case SSD_Components::CMT_Sharing_Mode::SHARED:
			val = "SHARED";
			break;
		case SSD_Components::CMT_Sharing_Mode::EQUAL_SIZE_PARTITIONING:
			val = "EQUAL_SIZE_PARTITIONING";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Plane_Allocation_Scheme";
	switch (Plane_Allocation_Scheme) {
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::CDPW:
			val = "CDPW";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::CDWP:
			val = "CDWP";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::CPDW:
			val = "CPDW";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::CPWD:
			val = "CPWD";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::CWDP:
			val = "CWDP";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::CWPD:
			val = "CWPD";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::DCPW:
			val = "DCPW";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::DCWP:
			val = "DCWP";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::DPCW:
			val = "DPCW";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::DPWC:
			val = "DPWC";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::DWCP:
			val = "DWCP";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::DWPC:
			val = "DWPC";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::PCDW:
			val = "PCDW";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::PCWD:
			val = "PCWD";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::PDCW:
			val = "PDCW";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::PDWC:
			val = "PDWC";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::PWCD:
			val = "PWCD";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::PWDC:
			val = "PWDC";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::WCDP:
			val = "WCDP";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::WCPD:
			val = "WCPD";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::WDCP:
			val = "WDCP";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::WDPC:
			val = "WDPC";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::WPCD:
			val = "WPCD";
			break;
		case SSD_Components::Flash_Plane_Allocation_Scheme_Type::WPDC:
			val = "WPDC";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Transaction_Scheduling_Policy";
	switch (Transaction_Scheduling_Policy) {
		case SSD_Components::Flash_Scheduling_Type::OUT_OF_ORDER:
			val = "OUT_OF_ORDER";
			break;
		case SSD_Components::Flash_Scheduling_Type::PRIORITY_OUT_OF_ORDER:
			val = "PRIORITY_OUT_OF_ORDER";
			break;
		case SSD_Components::Flash_Scheduling_Type::FLIN:
			val = "FLIN";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Configuration_ID";
	val = Configuration_ID;
	xmlwriter.Write_attribute_string(attr, val);

	attr = "OP_Capacity_Mode";
	val = Use_Fixed_User_Capacity_OP ? "FIXED_USER_CAPACITY" : "LEGACY_FIXED_PHYSICAL_CAPACITY";
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Target_OP_Ratio";
	val = std::to_string(Target_OP_Ratio);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "User_Blocks_Per_Plane";
	val = std::to_string(User_Blocks_Per_Plane);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Overprovisioning_Ratio";
	val = std::to_string(Overprovisioning_Ratio);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "GC_Exec_Threshold";
	val = std::to_string(GC_Exec_Threshold);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "GC_Block_Selection_Policy";
	switch (GC_Block_Selection_Policy) {
		case SSD_Components::GC_Block_Selection_Policy_Type::GREEDY:
			val = "GREEDY";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::RGA:
			val = "RGA";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE:
			val = "D_CHOICE";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE_GREEDY:
			val = "D_CHOICE_GREEDY";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE_COST_BENEFIT:
			val = "D_CHOICE_COST_BENEFIT";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::RANDOM:
			val = "RANDOM";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::RANDOM_P:
			val = "RANDOM_P";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::RANDOM_PP:
			val = "RANDOM_PP";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::FIFO:
			val = "FIFO";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::COST_BENEFIT:
			val = "COST_BENEFIT";
			break;
		case SSD_Components::GC_Block_Selection_Policy_Type::CCB:
			val = "CCB";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "GC_Age_Mode";
	switch (GC_Age_Mode) {
		case SSD_Components::GC_Age_Mode_Type::ALLOCATION:
			val = "ALLOCATION";
			break;
		case SSD_Components::GC_Age_Mode_Type::CLOSE:
			val = "CLOSE";
			break;
		case SSD_Components::GC_Age_Mode_Type::YOUNGEST_VALID:
			val = "YOUNGEST_VALID";
			break;
		case SSD_Components::GC_Age_Mode_Type::LAST_INVALIDATION:
			val = "LAST_INVALIDATION";
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	attr = "GC_D_Choices";
	val = std::to_string(GC_D_Choices);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "GC_Random_Seed";
	val = std::to_string(GC_Random_Seed);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "GC_Debug_Logging";
	val = GC_Debug_Logging ? "true" : "false";
	xmlwriter.Write_attribute_string(attr, val);
	
	attr = "Read_Refresh_Threshold";
	val = std::to_string(Read_Refresh_Threshold);
	xmlwriter.Write_attribute_string(attr, val);


	if (Read_Refresh_Threshold != 0 || read_reference_seen) {
		attr = "READ_REFERENCE"; val = std::to_string(ReadReference); xmlwriter.Write_attribute_string(attr, val);
	}
	attr = "WL_BEST_TO_WORST_READ_RATIO"; val = Model_double(ErrorStateModel.best_to_worst_read_ratio); xmlwriter.Write_attribute_string(attr, val);
	attr = "REFRESH_FBC"; val = Model_double(ErrorStateModel.refresh_fbc); xmlwriter.Write_attribute_string(attr, val);
	attr = "INITIAL_FBC"; val = Model_double(ErrorStateModel.initial_fbc); xmlwriter.Write_attribute_string(attr, val);
	attr = "IRREVERSIBLE_FRACTION"; val = Model_double(ErrorStateModel.irreversible_fraction); xmlwriter.Write_attribute_string(attr, val);
	attr = "CLEARING_RESIDUAL_FRACTION"; val = Model_double(ErrorStateModel.clearing_residual_fraction); xmlwriter.Write_attribute_string(attr, val);
	attr = "SIDE_EFFECT_SCALE"; val = Model_double(ErrorStateModel.side_effect_scale); xmlwriter.Write_attribute_string(attr, val);
	attr = "CLEARING_REDUCTION_RATIO"; val = Model_double(1.0 - ErrorStateModel.clearing_residual_fraction); xmlwriter.Write_attribute_string(attr, val);
	attr = "READTOLL_Initial_PE"; val = std::to_string(ReadTollInitialPE); xmlwriter.Write_attribute_string(attr, val);
	if (!initial_block_pe_file.empty()) {
		attr = "READTOLL_Initial_Block_PE_File"; xmlwriter.Write_attribute_string(attr, initial_block_pe_file);
	}
	attr = "READTOLL_Initial_Bake_Hours"; val = Model_double(ReadTollInitialBakeHours); xmlwriter.Write_attribute_string(attr, val);
	attr = "READTOLL_LDPC_Timing_Mode"; val = ReadTollLDPCTimingMode; xmlwriter.Write_attribute_string(attr, val);
	attr = "READTOLL_Reference_Block_RBER"; val = Model_double(ReadTollReferenceBlockRBER); xmlwriter.Write_attribute_string(attr, val);
	attr = "PAGE_TO_WL_MAP"; val = Model_page_to_wl_map(ErrorStateModel.page_to_wordline_map); xmlwriter.Write_attribute_string(attr, val);
	attr = "Derived_Error_Slope"; val = Model_double(ErrorStateModel.slope); xmlwriter.Write_attribute_string(attr, val);
	attr = "Derived_Base_Increment"; val = Model_double(ErrorStateModel.base_increment); xmlwriter.Write_attribute_string(attr, val);
	attr = "Derived_Residual_Increment"; val = Model_double(ErrorStateModel.residual_increment); xmlwriter.Write_attribute_string(attr, val);
	attr = "ECC_Retry_Enabled"; val = ECCRetry.enabled ? "true" : "false"; xmlwriter.Write_attribute_string(attr, val);
	attr = "ECC_Retry_Add_Latency"; val = ECCRetry.add_latency ? "true" : "false"; xmlwriter.Write_attribute_string(attr, val);
	attr = "ECC_Retry_Debug_Logging"; val = ECCRetry.debug_logging ? "true" : "false"; xmlwriter.Write_attribute_string(attr, val);
	for (unsigned int band = 0; band < 3; ++band) {
		attr = "ECC_Retry_Threshold_" + std::to_string(band + 1); val = Model_double(ECCRetry.thresholds[band]); xmlwriter.Write_attribute_string(attr, val);
	}

	attr = "Use_Copyback_for_GC";
	val = (Use_Copyback_for_GC ? "true" : "false");
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Preemptible_GC_Enabled";
	val = (Preemptible_GC_Enabled ? "true" : "false");
	xmlwriter.Write_attribute_string(attr, val);

	attr = "GC_Hard_Threshold";
	val = std::to_string(GC_Hard_Threshold);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Dynamic_Wearleveling_Enabled";
	val = (Dynamic_Wearleveling_Enabled ? "true" : "false");
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Static_Wearleveling_Enabled";
	val = (Static_Wearleveling_Enabled ? "true" : "false");
	xmlwriter.Write_attribute_string(attr, val);
	
	attr = "Static_Wearleveling_Threshold";
	val = std::to_string(Static_Wearleveling_Threshold);
	xmlwriter.Write_attribute_string(attr, val);
	
	attr = "Preferred_suspend_erase_time_for_read";
	val = std::to_string(Preferred_suspend_erase_time_for_read);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Preferred_suspend_erase_time_for_write";
	val = std::to_string(Preferred_suspend_erase_time_for_write);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Preferred_suspend_write_time_for_read";
	val = std::to_string(Preferred_suspend_write_time_for_read);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Flash_Channel_Count";
	val = std::to_string(Flash_Channel_Count);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Flash_Channel_Width";
	val = std::to_string(Flash_Channel_Width);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Channel_Transfer_Rate";
	val = std::to_string(Channel_Transfer_Rate);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Chip_No_Per_Channel";
	val = std::to_string(Chip_No_Per_Channel);
	xmlwriter.Write_attribute_string(attr, val);

	attr = "Flash_Comm_Protocol";
	switch (Flash_Comm_Protocol) {
		case SSD_Components::ONFI_Protocol::NVDDR2:
			val = "NVDDR2";
			break;
		default:
			break;
	}
	xmlwriter.Write_attribute_string(attr, val);

	Flash_Parameters.XML_serialize(xmlwriter);

	xmlwriter.Write_close_tag();
}

void Device_Parameter_Set::XML_deserialize(rapidxml::xml_node<> *node)
{
	initial_block_pe_file.clear();
	initial_pe_base_blocks_per_plane = 0;
	ReadTollInitialBlockPE.clear();
	ReadTollInitialPE = 0;
	try
	{
		for (auto param = node->first_node(); param; param = param->next_sibling()) {
			if (strcmp(param->name(), "Seed") == 0) {
				std::string val = param->value();
				Seed = std::stoi(val);
			} else if (strcmp(param->name(), "Enabled_Preconditioning") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				Enabled_Preconditioning = (val.compare("FALSE") == 0 ? false : true);
			} else if (strcmp(param->name(), "Memory_Type") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "FLASH") == 0)
					Memory_Type = NVM::NVM_Type::FLASH;
				else PRINT_ERROR("Unknown NVM type specified in the SSD configuration file")
			} else if (strcmp(param->name(), "HostInterface_Type") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "NVME") == 0) {
					HostInterface_Type = HostInterface_Types::NVME;
				} else if (strcmp(val.c_str(), "SATA") == 0) {
					HostInterface_Type = HostInterface_Types::SATA;
				} else {
					PRINT_ERROR("Unknown host interface type specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "IO_Queue_Depth") == 0) {
				std::string val = param->value();
				IO_Queue_Depth = (uint16_t) std::stoull(val);
			} else if (strcmp(param->name(), "Queue_Fetch_Size") == 0) {
				std::string val = param->value();
				Queue_Fetch_Size = (uint16_t) std::stoull(val);
			} else if (strcmp(param->name(), "Caching_Mechanism") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "SIMPLE") == 0) {
					Caching_Mechanism = SSD_Components::Caching_Mechanism::SIMPLE;
				} else if (strcmp(val.c_str(), "ADVANCED") == 0) {
					Caching_Mechanism = SSD_Components::Caching_Mechanism::ADVANCED;
				} else if(strcmp(val.c_str(), "RAID_PPC") == 0){
					Caching_Mechanism = SSD_Components::Caching_Mechanism::RAID_PPC;
				}else{
					PRINT_ERROR("Unknown data caching mechanism specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "Data_Cache_Sharing_Mode") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "SHARED") == 0) {
					Data_Cache_Sharing_Mode = SSD_Components::Cache_Sharing_Mode::SHARED;
				} else if (strcmp(val.c_str(), "EQUAL_PARTITIONING") == 0) {
					Data_Cache_Sharing_Mode = SSD_Components::Cache_Sharing_Mode::EQUAL_PARTITIONING;
				} else {
					PRINT_ERROR("Unknown data cache sharing mode specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "Data_Cache_Capacity") == 0) {
				std::string val = param->value();
				Data_Cache_Capacity = std::stoul(val);
			} else if (strcmp(param->name(), "Data_Cache_DRAM_Row_Size") == 0) {
				std::string val = param->value();
				Data_Cache_DRAM_Row_Size = std::stoul(val);
			} else if (strcmp(param->name(), "Data_Cache_DRAM_Data_Rate") == 0) {
				std::string val = param->value();
				Data_Cache_DRAM_Data_Rate = std::stoul(val);
			} else if (strcmp(param->name(), "Data_Cache_DRAM_Data_Busrt_Size") == 0) {
				std::string val = param->value();
				Data_Cache_DRAM_Data_Busrt_Size = std::stoul(val);
			} else if (strcmp(param->name(), "Data_Cache_DRAM_tRCD") == 0) {
				std::string val = param->value();
				Data_Cache_DRAM_tRCD = std::stoul(val);
			} else if (strcmp(param->name(), "Data_Cache_DRAM_tCL") == 0) {
				std::string val = param->value();
				Data_Cache_DRAM_tCL = std::stoul(val);
			} else if (strcmp(param->name(), "Data_Cache_DRAM_tRP") == 0) {
				std::string val = param->value();
				Data_Cache_DRAM_tRP = std::stoul(val);
			} else if (strcmp(param->name(), "Address_Mapping") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "PAGE_LEVEL") == 0) {
					Address_Mapping = SSD_Components::Flash_Address_Mapping_Type::PAGE_LEVEL;
				} else if (strcmp(val.c_str(), "HYBRID") == 0) {
					Address_Mapping = SSD_Components::Flash_Address_Mapping_Type::HYBRID;
				}else if(strcmp(val.c_str(), "RAID") == 0){
					Address_Mapping = SSD_Components::Flash_Address_Mapping_Type::RAID;
				}else {
					PRINT_ERROR("Unknown address mapping type specified in the SSD configuration file")
				}
			}
			else if (strcmp(param->name(), "Ideal_Mapping_Table") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				Ideal_Mapping_Table = (val.compare("FALSE") == 0 ? false : true);
			} else if (strcmp(param->name(), "CMT_Capacity") == 0) {
				std::string val = param->value();
				CMT_Capacity = std::stoul(val);
			} else if (strcmp(param->name(), "CMT_Sharing_Mode") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "SHARED") == 0) {
					CMT_Sharing_Mode = SSD_Components::CMT_Sharing_Mode::SHARED;
				} else if (strcmp(val.c_str(), "EQUAL_PARTITIONING") == 0) {
					CMT_Sharing_Mode = SSD_Components::CMT_Sharing_Mode::EQUAL_SIZE_PARTITIONING;
				} else {
					PRINT_ERROR("Unknown CMT sharing mode specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "Plane_Allocation_Scheme") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "CDPW") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::CDPW;
				} else if (strcmp(val.c_str(), "CDWP") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::CDWP;
				} else if (strcmp(val.c_str(), "CPDW") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::CPDW;
				} else if (strcmp(val.c_str(), "CPWD") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::CPWD;
				} else if (strcmp(val.c_str(), "CWDP") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::CWDP;
				} else if (strcmp(val.c_str(), "CWPD") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::CWPD;
				} else if (strcmp(val.c_str(), "DCPW") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::DCPW;
				} else if (strcmp(val.c_str(), "DCWP") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::DCWP;
				} else if (strcmp(val.c_str(), "DPCW") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::DPCW;
				} else if (strcmp(val.c_str(), "DPWC") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::DPWC;
				} else if (strcmp(val.c_str(), "DWCP") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::DWCP;
				} else if (strcmp(val.c_str(), "DWPC") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::DWPC;
				} else if (strcmp(val.c_str(), "PCDW") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::PCDW;
				} else if (strcmp(val.c_str(), "PCWD") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::PCWD;
				} else if (strcmp(val.c_str(), "PDCW") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::PDCW;
				} else if (strcmp(val.c_str(), "PDWC") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::PDWC;
				} else if (strcmp(val.c_str(), "PWCD") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::PWCD;
				} else if (strcmp(val.c_str(), "PWDC") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::PWDC;
				} else if (strcmp(val.c_str(), "WCDP") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::WCDP;
				} else if (strcmp(val.c_str(), "WCPD") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::WCPD;
				} else if (strcmp(val.c_str(), "WDCP") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::WDCP;
				} else if (strcmp(val.c_str(), "WDPC") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::WDPC;
				} else if (strcmp(val.c_str(), "WPCD") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::WPCD;
				} else if (strcmp(val.c_str(), "WPDC") == 0) {
					Plane_Allocation_Scheme = SSD_Components::Flash_Plane_Allocation_Scheme_Type::WPDC;
				} else {
					PRINT_ERROR("Unknown plane allocation scheme type specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "Transaction_Scheduling_Policy") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "OUT_OF_ORDER") == 0) {
					Transaction_Scheduling_Policy = SSD_Components::Flash_Scheduling_Type::OUT_OF_ORDER;
				}
				else if (strcmp(val.c_str(), "PRIORITY_OUT_OF_ORDER") == 0)
				{
					Transaction_Scheduling_Policy = SSD_Components::Flash_Scheduling_Type::PRIORITY_OUT_OF_ORDER;
				}
				else if (strcmp(val.c_str(), "FLIN") == 0)
				{
					Transaction_Scheduling_Policy = SSD_Components::Flash_Scheduling_Type::FLIN;
				} else {
					PRINT_ERROR("Unknown transaction scheduling type specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "Configuration_ID") == 0) {
				Configuration_ID = param->value();
			} else if (strcmp(param->name(), "OP_Capacity_Mode") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (val == "FIXED_USER_CAPACITY") {
					Use_Fixed_User_Capacity_OP = true;
				} else if (val == "LEGACY_FIXED_PHYSICAL_CAPACITY") {
					Use_Fixed_User_Capacity_OP = false;
				} else {
					PRINT_ERROR("Unknown OP_Capacity_Mode specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "Target_OP_Ratio") == 0) {
				Target_OP_Ratio = std::stod(param->value());
			} else if (strcmp(param->name(), "User_Blocks_Per_Plane") == 0) {
				User_Blocks_Per_Plane = (unsigned int)std::stoul(param->value());
			} else if (strcmp(param->name(), "Overprovisioning_Ratio") == 0) {
				std::string val = param->value();
				Overprovisioning_Ratio = std::stod(val);
				if(Overprovisioning_Ratio < 0.05) {
					PRINT_MESSAGE("The specified overprovisioning ratio is too small. The simluation may not run correctly.")
				}
			} else if (strcmp(param->name(), "GC_Exec_Threshold") == 0) {
				std::string val = param->value();
				GC_Exec_Threshold = std::stod(val);
			} else if (strcmp(param->name(), "GC_Block_Selection_Policy") == 0 || strcmp(param->name(), "GC_Policy") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "GREEDY") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::GREEDY;
				} else if (strcmp(val.c_str(), "RGA") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::RGA;
				} else if (strcmp(val.c_str(), "D_CHOICE") == 0 || strcmp(val.c_str(), "D-CHOICE") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE;
				} else if (strcmp(val.c_str(), "D_CHOICE_GREEDY") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE_GREEDY;
				} else if (strcmp(val.c_str(), "D_CHOICE_COST_BENEFIT") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::D_CHOICE_COST_BENEFIT;
				} else if (strcmp(val.c_str(), "RANDOM") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::RANDOM;
				} else if (strcmp(val.c_str(), "RANDOM_P") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::RANDOM_P;
				} else if (strcmp(val.c_str(), "RANDOM_PP") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::RANDOM_PP;
				} else if (strcmp(val.c_str(), "FIFO") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::FIFO;
				} else if (strcmp(val.c_str(), "COST_BENEFIT") == 0 || strcmp(val.c_str(), "COST-BENEFIT") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::COST_BENEFIT;
				} else if (strcmp(val.c_str(), "CCB") == 0) {
					GC_Block_Selection_Policy = SSD_Components::GC_Block_Selection_Policy_Type::CCB;
				} else {
					PRINT_ERROR("Unknown GC block selection policy specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "GC_Age_Mode") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "ALLOCATION") == 0) {
					GC_Age_Mode = SSD_Components::GC_Age_Mode_Type::ALLOCATION;
				} else if (strcmp(val.c_str(), "CLOSE") == 0) {
					GC_Age_Mode = SSD_Components::GC_Age_Mode_Type::CLOSE;
				} else if (strcmp(val.c_str(), "YOUNGEST_VALID") == 0) {
					GC_Age_Mode = SSD_Components::GC_Age_Mode_Type::YOUNGEST_VALID;
				} else if (strcmp(val.c_str(), "LAST_INVALIDATION") == 0) {
					GC_Age_Mode = SSD_Components::GC_Age_Mode_Type::LAST_INVALIDATION;
				} else {
					PRINT_ERROR("Unknown GC age mode specified in the SSD configuration file")
				}
			} else if (strcmp(param->name(), "GC_D_Choices") == 0) {
				GC_D_Choices = (unsigned int)std::stoul(param->value());
				if (GC_D_Choices == 0) {
					PRINT_ERROR("GC_D_Choices must be greater than zero")
				}
			} else if (strcmp(param->name(), "GC_Random_Seed") == 0) {
				GC_Random_Seed = (unsigned int)std::stoul(param->value());
			} else if (strcmp(param->name(), "GC_Debug_Logging") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				GC_Debug_Logging = strcmp(val.c_str(), "TRUE") == 0 || strcmp(val.c_str(), "1") == 0;
			} else if (strcmp(param->name(), "Read_Refresh_Threshold") == 0 ||
                strcmp(param->name(), "RR_READ_THRESHOLD") == 0) {
                const uint64_t threshold = Read_threshold_integer(param->value());
                if (read_threshold_seen && Read_Refresh_Threshold != threshold)
                    throw std::invalid_argument("Conflicting Read_Refresh_Threshold and RR_READ_THRESHOLD");
                Read_Refresh_Threshold = static_cast<unsigned int>(threshold);
                read_threshold_seen = true;

            } else if (strcmp(param->name(), "READ_REFERENCE") == 0) {
                configured_read_reference = Read_positive_integer(param->value(), "READ_REFERENCE");
                if (configured_read_reference > std::numeric_limits<unsigned int>::max())
                    throw std::invalid_argument("READ_REFERENCE exceeds unsigned integer range");
                read_reference_seen = true;
            } else if (strcmp(param->name(), "INITIAL_FBC") == 0) {
                ErrorStateModel.initial_fbc = Read_model_double(param->value(), "INITIAL_FBC");
            } else if (strcmp(param->name(), "REFRESH_FBC") == 0) {
                ErrorStateModel.refresh_fbc = Read_model_double(param->value(), "REFRESH_FBC");
            } else if (strcmp(param->name(), "IRREVERSIBLE_FRACTION") == 0) {
                ErrorStateModel.irreversible_fraction = Read_model_double(param->value(), "IRREVERSIBLE_FRACTION");
            } else if (strcmp(param->name(), "WL_BEST_TO_WORST_READ_RATIO") == 0) {
                ErrorStateModel.best_to_worst_read_ratio = Read_model_double(param->value(), "WL_BEST_TO_WORST_READ_RATIO");
            } else if (strcmp(param->name(), "SIDE_EFFECT_SCALE") == 0) {
                ErrorStateModel.side_effect_scale = Read_model_double(param->value(), "SIDE_EFFECT_SCALE");
            } else if (strcmp(param->name(), "CLEARING_RESIDUAL_FRACTION") == 0) {
                ErrorStateModel.clearing_residual_fraction = Read_model_double(param->value(), "CLEARING_RESIDUAL_FRACTION");
                clearing_residual_seen = true;
            } else if (strcmp(param->name(), "CLEARING_REDUCTION_RATIO") == 0) {
                configured_clearing_reduction = Read_model_double(param->value(), "CLEARING_REDUCTION_RATIO");
                clearing_reduction_seen = true;
            } else if (strcmp(param->name(), "READTOLL_Initial_PE") == 0) {
                const double pe = Read_model_double(param->value(), "READTOLL_Initial_PE");
                if (pe != std::floor(pe) || pe < 0 || pe > 1500) throw std::invalid_argument("ReadToll initial P/E must be an integer in [0,1500]");
                ReadTollInitialPE = static_cast<unsigned>(pe);
            } else if (strcmp(param->name(), "READTOLL_Initial_Block_PE_File") == 0) {
                initial_block_pe_file = param->value();
                if (initial_block_pe_file.empty()) throw std::invalid_argument("READTOLL_Initial_Block_PE_File is empty");
            } else if (strcmp(param->name(), "READTOLL_Initial_Block_PE_Base_Blocks_Per_Plane") == 0) {
                const double value = Read_model_double(param->value(), param->name());
                if (value != 512) throw std::invalid_argument("ReadToll expanded wear input requires 512 original blocks per plane");
                initial_pe_base_blocks_per_plane = static_cast<unsigned>(value);
            } else if (strcmp(param->name(), "READTOLL_Initial_Bake_Hours") == 0) {
                ReadTollInitialBakeHours = Read_model_double(param->value(), "READTOLL_Initial_Bake_Hours");
                if (ReadTollInitialBakeHours < 0 || ReadTollInitialBakeHours > 18) throw std::invalid_argument("ReadToll initial bake time must be in [0,18]");
            } else if (strcmp(param->name(), "READTOLL_LDPC_Timing_Mode") == 0) {
                if (std::strcmp(param->value(), ReadTollLDPCTimingMode) != 0)
                    throw std::invalid_argument("READTOLL_LDPC_Timing_Mode must be progressive");
            } else if (strcmp(param->name(), "READTOLL_Reference_Block_RBER") == 0) {
                ReadTollReferenceBlockRBER = Read_model_double(param->value(), "READTOLL_Reference_Block_RBER");
            } else if (strcmp(param->name(), "PAGE_TO_WL_MAP") == 0) {
                ErrorStateModel.page_to_wordline_map = Read_page_to_wl_map(param->value());
			} else if (strcmp(param->name(), "ECC_Retry_Enabled") == 0) {
				std::string value = param->value();
				std::transform(value.begin(), value.end(), value.begin(), ::toupper);
				if (value != "TRUE" && value != "FALSE" && value != "1" && value != "0")
					throw std::invalid_argument("ECC_Retry_Enabled must be true, false, 1, or 0");
				ECCRetry.enabled = value == "TRUE" || value == "1";
			} else if (strcmp(param->name(), "ECC_Retry_Add_Latency") == 0) {
				std::string value = param->value();
				std::transform(value.begin(), value.end(), value.begin(), ::toupper);
				if (value != "TRUE" && value != "FALSE" && value != "1" && value != "0")
					throw std::invalid_argument("ECC_Retry_Add_Latency must be true, false, 1, or 0");
				ECCRetry.add_latency = value == "TRUE" || value == "1";
			} else if (strcmp(param->name(), "ECC_Retry_Debug_Logging") == 0) {
				std::string value = param->value();
				std::transform(value.begin(), value.end(), value.begin(), ::toupper);
				if (value != "TRUE" && value != "FALSE" && value != "1" && value != "0")
					throw std::invalid_argument("ECC_Retry_Debug_Logging must be true, false, 1, or 0");
				ECCRetry.debug_logging = value == "TRUE" || value == "1";
			} else if (strcmp(param->name(), "ECC_Retry_Threshold_1") == 0) {
				ECCRetry.thresholds[0] = Read_model_double(param->value(), "ECC_Retry_Threshold_1");
			} else if (strcmp(param->name(), "ECC_Retry_Threshold_2") == 0) {
				ECCRetry.thresholds[1] = Read_model_double(param->value(), "ECC_Retry_Threshold_2");
			} else if (strcmp(param->name(), "ECC_Retry_Threshold_3") == 0) {
				ECCRetry.thresholds[2] = Read_model_double(param->value(), "ECC_Retry_Threshold_3");
			} else if (strcmp(param->name(), "Use_Copyback_for_GC") == 0) {
					std::string val = param->value();
					std::transform(val.begin(), val.end(), val.begin(), ::toupper);
					Use_Copyback_for_GC = (val.compare("FALSE") == 0 ? false : true);
			} else if (strcmp(param->name(), "Preemptible_GC_Enabled") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				Preemptible_GC_Enabled = (val.compare("FALSE") == 0? false : true);
			} else if (strcmp(param->name(), "GC_Hard_Threshold") == 0) {
				std::string val = param->value();
				GC_Hard_Threshold = std::stod(val);
			} else if (strcmp(param->name(), "Dynamic_Wearleveling_Enabled") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				Dynamic_Wearleveling_Enabled = (val.compare("FALSE") == 0 ? false : true);
			} else if (strcmp(param->name(), "Static_Wearleveling_Enabled") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				Static_Wearleveling_Enabled = (val.compare("FALSE") == 0 ? false : true);
			} else if (strcmp(param->name(), "Static_Wearleveling_Threshold") == 0) {
				std::string val = param->value();
				Static_Wearleveling_Threshold = std::stoul(val);
			} else if (strcmp(param->name(), "Prefered_suspend_erase_time_for_read") == 0) {
				std::string val = param->value();
				Preferred_suspend_erase_time_for_read = std::stoull(val);
			} else if (strcmp(param->name(), "Preferred_suspend_erase_time_for_write") == 0) {
				std::string val = param->value();
				Preferred_suspend_erase_time_for_write = std::stoull(val);
			} else if (strcmp(param->name(), "Preferred_suspend_write_time_for_read") == 0) {
				std::string val = param->value();
				Preferred_suspend_write_time_for_read = std::stoull(val);
			} else if (strcmp(param->name(), "Flash_Channel_Count") == 0) {
				std::string val = param->value();
				Flash_Channel_Count = std::stoul(val);
			} else if (strcmp(param->name(), "Flash_Channel_Width") == 0) {
				std::string val = param->value();
				Flash_Channel_Width = std::stoul(val);
			} else if (strcmp(param->name(), "Channel_Transfer_Rate") == 0) {
				std::string val = param->value();
				Channel_Transfer_Rate = std::stoul(val);
			} else if (strcmp(param->name(), "Chip_No_Per_Channel") == 0) {
				std::string val = param->value();
				Chip_No_Per_Channel = std::stoul(val);
			} else if (strcmp(param->name(), "Flash_Comm_Protocol") == 0) {
				std::string val = param->value();
				std::transform(val.begin(), val.end(), val.begin(), ::toupper);
				if (strcmp(val.c_str(), "NVDDR2") == 0) {
					Flash_Comm_Protocol = SSD_Components::ONFI_Protocol::NVDDR2;
				} else {
					PRINT_ERROR("Unknown flash communication protocol type specified in the SSD configuration file")
				}
			}
			else if (strcmp(param->name(), "Flash_Parameter_Set") == 0)
			{
				Flash_Parameters.XML_deserialize(param);
			}
		}
	}
	catch (const std::exception& error)
	{
		PRINT_ERROR("Error in Device_Parameter_Set: " << error.what())
	}
}

void Device_Parameter_Set::Finalize_OP_Configuration()
{
    try {
        if (read_reference_seen) {
            if (read_threshold_seen && Read_Refresh_Threshold != 0 && configured_read_reference != Read_Refresh_Threshold)
                throw std::invalid_argument("Conflicting READ_REFERENCE and Read_Refresh_Threshold/RR_READ_THRESHOLD");
            if (!read_threshold_seen) Read_Refresh_Threshold = static_cast<unsigned int>(configured_read_reference);
        }
        // The error model needs a positive reference even when count-based refresh is off.
        ReadReference = read_reference_seen ? configured_read_reference : (Read_Refresh_Threshold != 0 ? Read_Refresh_Threshold : 25000);
        if (clearing_reduction_seen) {
            if (configured_clearing_reduction < 0.0 || configured_clearing_reduction > 1.0)
                throw std::invalid_argument("CLEARING_REDUCTION_RATIO must be in [0,1]");
            if (clearing_residual_seen && std::abs(configured_clearing_reduction
                    + ErrorStateModel.clearing_residual_fraction - 1.0) > 1e-12)
                throw std::invalid_argument("CLEARING_REDUCTION_RATIO and CLEARING_RESIDUAL_FRACTION must sum to 1");
            if (!clearing_residual_seen)
                ErrorStateModel.clearing_residual_fraction = 1.0 - configured_clearing_reduction;
        }
        ErrorStateModel.read_reference = ReadReference;
        ErrorStateModel.Validate_and_derive();
        ECCRetry.Validate();
        if (ReadTollReferenceBlockRBER < 0 || ReadTollReferenceBlockRBER > .013)
            throw std::invalid_argument("ReadToll reference block RBER must be in [0, 0.013]");
        if (!initial_block_pe_file.empty() && ReadTollInitialPE != 0)
            throw std::invalid_argument("READTOLL_Initial_PE must be zero or omitted with READTOLL_Initial_Block_PE_File");
        if (ReadTollReferenceBlockRBER > 0 && ((!ReadTollInitialPE && initial_block_pe_file.empty()) || ECCRetry.enabled))
            throw std::invalid_argument("ReadToll online LDPC requires initial wear and ECC_Retry_Enabled=false");
        SSD_Components::Build_page_to_wordline_map(Flash_Parameters.Flash_Technology,
            Flash_Parameters.Page_No_Per_Block, ErrorStateModel.page_to_wordline_map);
    } catch (const std::exception& error) { PRINT_ERROR(error.what()) }

	if (!Use_Fixed_User_Capacity_OP) {
		if (Overprovisioning_Ratio < 0.0 || Overprovisioning_Ratio >= 1.0) {
			PRINT_ERROR("Overprovisioning_Ratio must be in [0, 1)")
		}
		Actual_OP_Ratio = Overprovisioning_Ratio == 1.0 ? 0.0 :
			Overprovisioning_Ratio / (1.0 - Overprovisioning_Ratio);
		return;
	}

	if (Target_OP_Ratio <= 0.0 || User_Blocks_Per_Plane == 0) {
		PRINT_ERROR("FIXED_USER_CAPACITY requires Target_OP_Ratio > 0 and User_Blocks_Per_Plane > 0")
	}

	double requested_physical_blocks = (double)User_Blocks_Per_Plane * (1.0 + Target_OP_Ratio);
	unsigned int physical_blocks = (unsigned int)std::llround(requested_physical_blocks);
	if (physical_blocks <= User_Blocks_Per_Plane) {
		PRINT_ERROR("Target_OP_Ratio does not provide any physical OP blocks")
	}

	Flash_Parameters.Block_No_Per_Plane = physical_blocks;
	Overprovisioning_Ratio = 1.0 - (double)User_Blocks_Per_Plane / (double)physical_blocks;
	Actual_OP_Ratio = ((double)physical_blocks - (double)User_Blocks_Per_Plane) /
		(double)User_Blocks_Per_Plane;
}

void Device_Parameter_Set::Load_READTOLL_Initial_Block_PE(const std::string& config_path)
{
    if (initial_block_pe_file.empty()) return;

    std::string path = initial_block_pe_file;
    const bool absolute = path[0] == '/' || path[0] == '\\' || (path.size() > 2 && path[1] == ':');
    const size_t separator = config_path.find_last_of("/\\");
    if (!absolute && separator != std::string::npos) path = config_path.substr(0, separator + 1) + path;
    std::ifstream source(path);
    if (!source) throw std::runtime_error("Cannot open ReadToll block P/E file: " + path);

    size_t block_count = 1;
    for (unsigned dimension : {Flash_Channel_Count, Chip_No_Per_Channel, Flash_Parameters.Die_No_Per_Chip,
                               Flash_Parameters.Plane_No_Per_Die, Flash_Parameters.Block_No_Per_Plane}) {
        if (!dimension || block_count > ReadTollInitialBlockPE.max_size() / dimension)
            throw std::invalid_argument("Invalid physical geometry for ReadToll block P/E initialization");
        block_count *= dimension;
    }

    std::vector<unsigned> counts;
    counts.reserve(block_count);
    std::string line;
    for (size_t index = 0; index < block_count; ++index) {
        const std::string location = path + ":" + std::to_string(index + 1);
        if (!std::getline(source, line)) throw std::runtime_error(location + ": missing block P/E value");
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line.find_first_not_of("0123456789") != std::string::npos)
            throw std::invalid_argument(location + ": expected one unsigned decimal integer");
        uint64_t count = 0;
        for (char digit : line) {
            count = 10 * count + (digit - '0');
            if (count >= Flash_Parameters.Block_PE_Cycles_Limit)
                throw std::out_of_range(location + ": initial P/E reaches or exceeds Block_PE_Cycles_Limit");
        }
        counts.push_back(static_cast<unsigned>(count));
    }
    if (initial_pe_base_blocks_per_plane) {
        const size_t base = initial_pe_base_blocks_per_plane;
        const size_t blocks = Flash_Parameters.Block_No_Per_Plane;
        if (blocks != 2 * base) throw std::invalid_argument("ReadToll expanded wear input requires a doubled physical plane");
        ReadTollInitialBlockPE.resize(block_count);
        for (size_t i = 0; i < block_count; ++i) {
            const size_t local = i % blocks;
            const size_t source = (local >= base ? block_count / 2 : 0) + (i / blocks) * base + local % base;
            ReadTollInitialBlockPE[i] = counts[source];
        }
    } else {
        ReadTollInitialBlockPE.swap(counts);
    }
}
