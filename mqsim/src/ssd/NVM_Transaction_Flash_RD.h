#ifndef NVM_TRANSACTION_FLASH_RD_H
#define NVM_TRANSACTION_FLASH_RD_H

#include "../nvm_chip/flash_memory/FlashTypes.h"
#include "NVM_Transaction_Flash.h"



namespace SSD_Components
{
	// Explicit physical read purpose. Maintenance reads never recursively retry.
	enum class Read_Operation_Kind {
		FOREGROUND, CLEARING, RR_MIGRATION, GC_MIGRATION, METADATA, OTHER_INTERNAL
	};

	class NVM_Transaction_Flash_WR;
	class NVM_Transaction_Flash_RD : public NVM_Transaction_Flash
	{
	public:
		NVM_Transaction_Flash_RD(Transaction_Source_Type source, stream_id_type stream_id,
			unsigned int data_size_in_byte, LPA_type lpa, PPA_type ppa,
			SSD_Components::User_Request* related_user_IO_request, NVM::memory_content_type content, NVM_Transaction_Flash_WR* related_write,
			page_status_type read_sectors_bitmap, data_timestamp_type data_timestamp);
		NVM_Transaction_Flash_RD(Transaction_Source_Type source, stream_id_type stream_id,
			unsigned int data_size_in_byte, LPA_type lpa, PPA_type ppa, const NVM::FlashMemory::Physical_Page_Address& address,
			SSD_Components::User_Request* related_user_IO_request, NVM::memory_content_type content, NVM_Transaction_Flash_WR* related_write,
			page_status_type read_sectors_bitmap, data_timestamp_type data_timestamp);
		NVM_Transaction_Flash_RD(Transaction_Source_Type source, stream_id_type stream_id,
			unsigned int data_size_in_byte, LPA_type lpa, PPA_type ppa,
			SSD_Components::User_Request* related_user_IO_request, IO_Flow_Priority_Class::Priority priority_class, NVM::memory_content_type content,
			page_status_type read_sectors_bitmap, data_timestamp_type data_timestamp);
		NVM_Transaction_Flash_RD(Transaction_Source_Type source, stream_id_type stream_id,
			unsigned int data_size_in_byte, LPA_type lpa, PPA_type ppa,
			SSD_Components::User_Request* related_user_IO_request, NVM::memory_content_type content,
			page_status_type read_sectors_bitmap, data_timestamp_type data_timestamp);
		NVM::memory_content_type Content; //The content of this transaction
		NVM_Transaction_Flash_WR* RelatedWrite;		//Is this read request related to another write request and provides update data (for partial page write)
		page_status_type read_sectors_bitmap;
		data_timestamp_type DataTimeStamp;
		NVM_Transaction_Flash* RelatedErase = nullptr;
		Read_Operation_Kind read_operation_kind = Read_Operation_Kind::OTHER_INTERNAL;
		unsigned int extra_retry_count = 0;
		unsigned int read_pass_count = 1; // Modeled physical reads and read-disturb accounting.
		unsigned int read_service_pass_count = 1; // Array time only; configurable independently.
		unsigned int readtoll_ldpc_level = 0; // Zero uses legacy ECC timing.
		unsigned int readtoll_nominal_extra_us = 0;
		double readtoll_read_age_hours = 0;
		sim_time_type readtoll_ldpc_applied_ns = 0; // Extra service time actually charged to the die.
		bool retry_decided = false;
		double retry_fbc_at_start = 0.0;
		sim_time_type retry_base_read_time = 0;
		unsigned int retry_erase_generation = 0;
	};
}

#endif // !NVM_TRANSACTION_FLASH_RD_H
