#ifndef NVM_TRANSACTION_FLASH_H
#define NVM_TRANSACTION_FLASH_H

#include <string>
#include <list>
#include<cstdint>
#include "../sim/Sim_Defs.h"
#include "../sim/Sim_Event.h"
#include "../sim/Engine.h"
#include "../nvm_chip/flash_memory/FlashTypes.h"
#include "../nvm_chip/flash_memory/Flash_Chip.h"
#include "../nvm_chip/flash_memory/Physical_Page_Address.h"
#include "NVM_Transaction.h"
#include "User_Request.h"

namespace SSD_Components
{
	class User_Request;

	class NVM_Transaction_Flash : public NVM_Transaction
	{
	public:
		NVM_Transaction_Flash(Transaction_Source_Type source, Transaction_Type type, stream_id_type stream_id,
			unsigned int data_size_in_byte, LPA_type lpa, PPA_type ppa, User_Request* user_request, IO_Flow_Priority_Class::Priority priority_class);
		NVM_Transaction_Flash(Transaction_Source_Type source, Transaction_Type type, stream_id_type stream_id,
			unsigned int data_size_in_byte, LPA_type lpa, PPA_type ppa, const NVM::FlashMemory::Physical_Page_Address& address, User_Request* user_request, IO_Flow_Priority_Class::Priority priority_class);
		NVM::FlashMemory::Physical_Page_Address Address;
		unsigned int Data_and_metadata_size_in_byte; //number of bytes contained in the request: bytes in the real page + bytes of metadata

		LPA_type LPA;
		PPA_type PPA;
		bool SuspendRequired;
		bool Physical_address_determined;
		sim_time_type Estimated_alone_waiting_time;//Used in scheduling methods, such as FLIN, where fairness and QoS is considered in scheduling
		bool FLIN_Barrier;//Especially used in queue reordering in FLIN scheduler
		int *relatedCount = nullptr;
		bool cacheEj = false;
		// Maintenance metadata only. PHY retains normal transaction ownership.
		// Snapshot while the host request is alive: another PHY completion
		// subscriber may release UserIORequest before the maintenance callback.
		const bool Is_host_read;
		bool Is_active_clearing = false;
		bool Is_readtoll_migration = false;
		bool Is_readtoll_migration_urgent = false;
		bool Clearing_read_succeeded = true;
		unsigned int Clearing_erase_generation = 0;
		LPA_type forREADLPA = 0;
		sim_time_type TSU_enqueue_time = 0;
		uint64_t Queue_depth_at_submit = 0;
	private:

	};
}

#endif // !FLASH_TRANSACTION_H
