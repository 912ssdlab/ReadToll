#include "NVM_PHY_ONFI.h"

namespace SSD_Components {
	void NVM_PHY_ONFI::ConnectToTransactionServicedSignal(TransactionServicedHandlerType function)
	{
		connectedTransactionServicedHandlers.push_back(function);
	}

	void NVM_PHY_ONFI::ConnectToReadExecutionStartedSignal(ReadExecutionStartedHandlerType function)
	{
		connectedReadExecutionStartedHandlers.push_back(function);
	}

	void NVM_PHY_ONFI::broadcastReadExecutionStartedSignal(NVM_Transaction_Flash_RD* transaction, sim_time_type base_tR)
	{
		for (auto handler : connectedReadExecutionStartedHandlers) {
			handler(transaction, base_tR);
		}
	}

	void NVM_PHY_ONFI::ConnectToCopybackReadCompletedSignal(CopybackReadCompletedHandlerType function)
	{
		connectedCopybackReadCompletedHandlers.push_back(function);
	}

	void NVM_PHY_ONFI::broadcastCopybackReadCompletedSignal(NVM_Transaction_Flash* transaction)
	{
		for (auto handler : connectedCopybackReadCompletedHandlers) {
			handler(transaction);
		}
	}

	/*
	* Different FTL components maybe waiting for a transaction to be finished:
	* HostInterface: For user reads and writes
	* Address_Mapping_Unit: For mapping reads and writes
	* TSU: For the reads that must be finished for partial writes (first read non updated parts of page data and then merge and write them into the new page)
	* GarbageCollector: For gc reads, writes, and erases
	*/
	void NVM_PHY_ONFI::broadcastTransactionServicedSignal(NVM_Transaction_Flash* transaction)
	{
		std::vector<std::pair<flash_channel_ID_type, flash_chip_ID_type>> mayDo;
		for (std::vector<TransactionServicedHandlerType>::iterator it = connectedTransactionServicedHandlers.begin();
			it != connectedTransactionServicedHandlers.end(); it++) {
			if(transaction->Type == Transaction_Type::READ){
				NVM_Transaction_Flash_RD *readtr = (NVM_Transaction_Flash_RD *)transaction;
				if(readtr->RelatedWrite && readtr->Address.ChannelID != readtr->RelatedWrite->Address.ChannelID){
					mayDo.push_back({readtr->RelatedWrite->Address.ChannelID, readtr->RelatedWrite->Address.ChipID});
				}
				if(readtr->RelatedErase && readtr->Address.ChannelID != reinterpret_cast<NVM_Transaction_Flash_ER*>(readtr->RelatedErase)->Address.ChannelID){
					mayDo.push_back({reinterpret_cast<NVM_Transaction_Flash_ER*>(readtr->RelatedErase)->Address.ChannelID, reinterpret_cast<NVM_Transaction_Flash_ER*>(readtr->RelatedErase)->Address.ChipID});
				}
			}
			(*it)(transaction);
		}
		
		
		delete transaction;//This transaction has been consumed and no more needed

		for(auto &key : mayDo){
			if(Get_channel_status(key.first) == BusChannelStatus::IDLE){
				NVM::FlashMemory::Flash_Chip* chip = Get_chip(key.first, key.second);
				if(GetChipStatus(chip) == ChipStatus::IDLE){
					broadcastChipIdleSignal(chip);
				}
			}
		}
	}

	void NVM_PHY_ONFI::ConnectToChannelIdleSignal(ChannelIdleHandlerType function)
	{
		connectedChannelIdleHandlers.push_back(function);
	}

	void NVM_PHY_ONFI::broadcastChannelIdleSignal(flash_channel_ID_type channelID)
	{
		for (std::vector<ChannelIdleHandlerType>::iterator it = connectedChannelIdleHandlers.begin();
			it != connectedChannelIdleHandlers.end(); it++) {
			(*it)(channelID);
		}
	}

	void NVM_PHY_ONFI::ConnectToChipIdleSignal(ChipIdleHandlerType function)
	{
		connectedChipIdleHandlers.push_back(function);
	}

	void NVM_PHY_ONFI::broadcastChipIdleSignal(NVM::FlashMemory::Flash_Chip* chip)
	{
		for (std::vector<ChipIdleHandlerType>::iterator it = connectedChipIdleHandlers.begin();
			it != connectedChipIdleHandlers.end(); it++) {
			(*it)(chip);
		}
	}
}
