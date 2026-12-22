#include "Flash_Block_Manager.h"
#include "Stats.h"
#include "LayerWeights.h"
#include "ReplayPhase.h"
#include "../exec/Device_Parameter_Set.h"
#include <algorithm>
#include <limits>
#include <numeric>
#include <random>
#include <cstring>

namespace SSD_Components
{
	namespace {
		void Media_fingerprint_word(uint64_t& hash, uint64_t value)
		{
			// FNV-1a with an explicit byte order, independent of std::hash.
			for (unsigned int byte = 0; byte < 8; ++byte) {
				hash ^= (value >> (8 * byte)) & uint64_t(0xff);
				hash *= uint64_t(1099511628211ULL);
			}
		}
		void Media_fingerprint_double(uint64_t& hash, double value)
		{
			static_assert(sizeof(double) == sizeof(uint64_t), "Media fingerprint requires 64-bit double");
			uint64_t bits;
			std::memcpy(&bits, &value, sizeof(bits));
			Media_fingerprint_word(hash, bits);
		}
	}
	unsigned int Block_Pool_Slot_Type::Page_vector_size = 0;
	unsigned int Block_Pool_Slot_Type::Pages_no_per_block = 0;

	uint64_t Flash_Block_Manager_Base::Readonly_warm_fingerprint(NVM_PHY_ONFI* controller) const
	{
		// Freeze a reproducible view at the drained warm-up boundary. Traverse actual
		// blocks in physical order and hash integer values, never pointer addresses.
		uint64_t hash = uint64_t(14695981039346656037ULL);
		auto add = [&](uint64_t value) { Media_fingerprint_word(hash, value); };
		add(channel_count); add(chip_no_per_channel); add(die_no_per_chip);
		add(plane_no_per_die); add(block_no_per_plane); add(pages_no_per_block);
		add(global_host_page_write_seq);
		for (unsigned int c = 0; c < channel_count; ++c)
		for (unsigned int h = 0; h < chip_no_per_channel; ++h)
		for (unsigned int d = 0; d < die_no_per_chip; ++d)
		for (unsigned int p = 0; p < plane_no_per_die; ++p) {
			const auto& plane = plane_manager[c][h][d][p];
			if (!plane.Ongoing_erase_operations.empty())
				throw std::logic_error("Warm phase ended before NAND maintenance drained");
			add(plane.Free_pages_count); add(plane.Valid_pages_count); add(plane.Invalid_pages_count);
			add(plane.Free_block_pool.size());
			for (const auto& free_block : plane.Free_block_pool) {
				add(free_block.first); add(free_block.second->BlockID);
			}
			auto frontier = [&](const Block_Pool_Slot_Type* block) {
				add(block ? block->BlockID : block_no_per_plane);
			};
			for (unsigned int s = 0; s < total_concurrent_streams_no; ++s) {
				frontier(plane.Data_wf[s]); frontier(plane.Translation_wf[s]); frontier(plane.GC_wf[s]);
			}
			frontier(plane.Raid_wf);
			for (unsigned int b = 0; b < block_no_per_plane; ++b) {
				const auto& block = plane.Blocks[b];
				if (block.Has_ongoing_gc_wl || block.Ongoing_user_read_count || block.Ongoing_user_program_count)
					throw std::logic_error("Warm phase ended with pending NAND block activity");
				add(block.Erase_count); add(block.Initial_erase_count); add(block.Read_count);
				add(block.Stream_id); add(block.Holds_mapping_data); add(block.Holds_RAID_data);
				add(block.Current_page_write_index); add(block.Last_write_time);
				add(block.Allocation_seq); add(block.Close_seq); add(block.Last_invalidation_seq);
				for (unsigned int word = 0; word < Block_Pool_Slot_Type::Page_vector_size; ++word) {
					add(block.Invalid_page_bitmap[word]); add(block.Semi_page_bitmap[word]);
				}
				if (block.readtoll_program_time.size() != pages_no_per_block)
					throw std::logic_error("Missing ReadToll per-page program timestamps");
				for (unsigned int page = 0; page < pages_no_per_block; ++page) {
					add(block.readtoll_program_time[page]); add(block.Page_host_write_seq[page]);
					if (page < block.Current_page_write_index &&
						!(block.Invalid_page_bitmap[page / 64] & (uint64_t(1) << (page % 64))))
						add(controller->Get_metadata(c, h, d, p, b, page));
				}
			}
		}
		return hash;
	}
	Flash_Block_Manager_Base::Flash_Block_Manager_Base(GC_and_WL_Unit_Base* gc_and_wl_unit, unsigned int max_allowed_block_erase_count, unsigned int total_concurrent_streams_no,
		unsigned int channel_count, unsigned int chip_no_per_channel, unsigned int die_no_per_chip, unsigned int plane_no_per_die,
		unsigned int block_no_per_plane, unsigned int page_no_per_block)
		: gc_and_wl_unit(gc_and_wl_unit), max_allowed_block_erase_count(max_allowed_block_erase_count), total_concurrent_streams_no(total_concurrent_streams_no),
		channel_count(channel_count), chip_no_per_channel(chip_no_per_channel), die_no_per_chip(die_no_per_chip), plane_no_per_die(plane_no_per_die),
		block_no_per_plane(block_no_per_plane), pages_no_per_block(page_no_per_block), global_host_page_write_seq(0)
	{
		// Every strategy sees the same seeded, immutable physical WL parameters.
		// Independent uniform multipliers, per-block normalization and scaling to
		// N_ref are experiment assumptions; the 1.42 range references DEAR.
		std::mt19937 tolerance_rng(Device_Parameter_Set::Seed);
		// Appending a bank to each plane must not advance the generator for
		// the original blocks in the subsequent planes.
		std::mt19937 extension_rng(static_cast<unsigned>(Device_Parameter_Set::Seed) + 1U);
		const std::vector<unsigned int> page_to_wordline = Build_page_to_wordline_map(
			Device_Parameter_Set::Flash_Parameters.Flash_Technology, pages_no_per_block,
			Device_Parameter_Set::ErrorStateModel.page_to_wordline_map);
		const auto& initial_wear = Device_Parameter_Set::ReadTollInitialBlockPE;
		const bool track_program_time = !initial_wear.empty() || Device_Parameter_Set::ReadTollInitialPE != 0;
		std::size_t wear_index = 0;
		if (track_program_time &&
            (Device_Parameter_Set::Flash_Parameters.Flash_Technology != Flash_Technology_Type::TLC ||
             *std::max_element(page_to_wordline.begin(), page_to_wordline.end()) >= readtoll::LayerCount))
            throw std::invalid_argument("ReadToll requires a TLC page map into layers 0..257");
        uint64_t media_fingerprint = uint64_t(14695981039346656037ULL);
		Media_fingerprint_double(media_fingerprint, Device_Parameter_Set::ErrorStateModel.initial_fbc);
		plane_manager = new PlaneBookKeepingType***[channel_count];
		Block_Pool_Slot_Type::Pages_no_per_block = pages_no_per_block;
		for (unsigned int channelID = 0; channelID < channel_count; channelID++) {
			plane_manager[channelID] = new PlaneBookKeepingType**[chip_no_per_channel];
			for (unsigned int chipID = 0; chipID < chip_no_per_channel; chipID++) {
				plane_manager[channelID][chipID] = new PlaneBookKeepingType*[die_no_per_chip];
				for (unsigned int dieID = 0; dieID < die_no_per_chip; dieID++) {
					plane_manager[channelID][chipID][dieID] = new PlaneBookKeepingType[plane_no_per_die];

					//Initialize plane book keeping data structure
					for (unsigned int planeID = 0; planeID < plane_no_per_die; planeID++) {
						plane_manager[channelID][chipID][dieID][planeID].Total_pages_count = block_no_per_plane * pages_no_per_block;
						plane_manager[channelID][chipID][dieID][planeID].Free_pages_count = block_no_per_plane * pages_no_per_block;
						plane_manager[channelID][chipID][dieID][planeID].Valid_pages_count = 0;
						plane_manager[channelID][chipID][dieID][planeID].Invalid_pages_count = 0;
						plane_manager[channelID][chipID][dieID][planeID].Ongoing_erase_operations.clear();
						plane_manager[channelID][chipID][dieID][planeID].Blocks = new Block_Pool_Slot_Type[block_no_per_plane];
						
						auto* erase_histogram = Stats::Block_erase_histogram[channelID][chipID][dieID][planeID];
						// Initialize the block pool in physical address order.
						for (unsigned int blockID = 0; blockID < block_no_per_plane; blockID++) {
							auto& block = plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID];
							if (track_program_time) {
								block.readtoll_program_time.assign(pages_no_per_block, INVALID_TIME_STAMP);
							}
							auto& physical_rng = blockID >= 512 ? extension_rng : tolerance_rng;
							block.dynamic_error_state.Initialize(Device_Parameter_Set::ErrorStateModel, page_to_wordline, physical_rng);
							Media_fingerprint_word(media_fingerprint, channelID);
							Media_fingerprint_word(media_fingerprint, chipID);
							Media_fingerprint_word(media_fingerprint, dieID);
							Media_fingerprint_word(media_fingerprint, planeID);
							Media_fingerprint_word(media_fingerprint, blockID);
							if (!initial_wear.empty()) {
								block.Initial_erase_count = initial_wear.at(wear_index++);
								Media_fingerprint_word(media_fingerprint, block.Initial_erase_count);
							}
							for (unsigned int wl : block.dynamic_error_state.page_to_wordline)
								Media_fingerprint_word(media_fingerprint, wl);
							for (double limit : block.dynamic_error_state.wordline_read_limits)
								Media_fingerprint_double(media_fingerprint, limit);
							block.Read_refresh_threshold = Device_Parameter_Set::Read_Refresh_Threshold;
							block.Strongest_wordline_read_limit = static_cast<uint64_t>(std::ceil(*std::max_element(
								block.dynamic_error_state.wordline_read_limits.begin(), block.dynamic_error_state.wordline_read_limits.end())));
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].BlockID = blockID;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Current_page_write_index = 0;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Current_status = Block_Service_Status::IDLE;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Invalid_page_count = 0;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Semi_page_count = 0;
							block.Erase_count = block.Initial_erase_count;
							++erase_histogram[std::min(block.Erase_count, max_allowed_block_erase_count)];
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Holds_mapping_data = false;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Has_ongoing_gc_wl = false;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Erase_transaction = NULL;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Ongoing_user_program_count = 0;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Ongoing_user_read_count = 0;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Last_write_time = INVALID_TIME_STAMP;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Allocation_seq = 0;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Close_seq = 0;
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Last_invalidation_seq = 0;
							Block_Pool_Slot_Type::Page_vector_size = pages_no_per_block / (sizeof(uint64_t) * 8) + (pages_no_per_block % (sizeof(uint64_t) * 8) == 0 ? 0 : 1);
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Invalid_page_bitmap = new uint64_t[Block_Pool_Slot_Type::Page_vector_size];
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Semi_page_bitmap = new uint64_t[Block_Pool_Slot_Type::Page_vector_size];
							plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Page_host_write_seq = new uint64_t[pages_no_per_block]();
							for (unsigned int i = 0; i < Block_Pool_Slot_Type::Page_vector_size; i++) {
								plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Invalid_page_bitmap[i] = All_VALID_PAGE;
								plane_manager[channelID][chipID][dieID][planeID].Blocks[blockID].Semi_page_bitmap[i] = All_VALID_PAGE;
							}
							plane_manager[channelID][chipID][dieID][planeID].Add_to_free_block_pool(&block, Device_Parameter_Set::Dynamic_Wearleveling_Enabled);
						}
						plane_manager[channelID][chipID][dieID][planeID].Data_wf = new Block_Pool_Slot_Type*[total_concurrent_streams_no];
						plane_manager[channelID][chipID][dieID][planeID].Translation_wf = new Block_Pool_Slot_Type*[total_concurrent_streams_no];
						plane_manager[channelID][chipID][dieID][planeID].GC_wf = new Block_Pool_Slot_Type*[total_concurrent_streams_no];
						for (unsigned int stream_cntr = 0; stream_cntr < total_concurrent_streams_no; stream_cntr++) {
							plane_manager[channelID][chipID][dieID][planeID].Data_wf[stream_cntr] = NULL;
							plane_manager[channelID][chipID][dieID][planeID].Translation_wf[stream_cntr] = NULL;
							plane_manager[channelID][chipID][dieID][planeID].GC_wf[stream_cntr] = NULL;
						}
						plane_manager[channelID][chipID][dieID][planeID].Raid_wf = NULL;
					}
				}
			}
		}
		if (!initial_wear.empty()) {
			const auto bounds = std::minmax_element(initial_wear.begin(), initial_wear.end());
			std::cout << "READTOLL_INITIAL_BLOCK_PE blocks=" << wear_index
				<< " first=" << initial_wear.front() << " last=" << initial_wear.back()
				<< " min=" << *bounds.first << " max=" << *bounds.second
				<< " sum=" << std::accumulate(initial_wear.begin(), initial_wear.end(), uint64_t(0)) << std::endl;
		}
		const char* mapping_name = !Device_Parameter_Set::ErrorStateModel.page_to_wordline_map.empty() ? "explicit"
			: Device_Parameter_Set::Flash_Parameters.Flash_Technology == Flash_Technology_Type::MLC ? "MLC_existing_pair" : "SLC_existing_page";
		std::cout << "RELIABILITY_MEDIA_LAYOUT seed=" << Device_Parameter_Set::Seed
			<< " fingerprint=" << media_fingerprint
			<< " wl_ratio=" << Device_Parameter_Set::ErrorStateModel.best_to_worst_read_ratio
			<< " mapping=" << mapping_name << std::endl;
	}

	Flash_Block_Manager_Base::~Flash_Block_Manager_Base() 
	{
		for (unsigned int channel_id = 0; channel_id < channel_count; channel_id++) {
			for (unsigned int chip_id = 0; chip_id < chip_no_per_channel; chip_id++) {
				for (unsigned int die_id = 0; die_id < die_no_per_chip; die_id++) {
					for (unsigned int plane_id = 0; plane_id < plane_no_per_die; plane_id++) {
						for (unsigned int blockID = 0; blockID < block_no_per_plane; blockID++) {
							delete[] plane_manager[channel_id][chip_id][die_id][plane_id].Blocks[blockID].Invalid_page_bitmap;
							delete[] plane_manager[channel_id][chip_id][die_id][plane_id].Blocks[blockID].Semi_page_bitmap;
							delete[] plane_manager[channel_id][chip_id][die_id][plane_id].Blocks[blockID].Page_host_write_seq;
						}
						delete[] plane_manager[channel_id][chip_id][die_id][plane_id].Blocks;
						delete[] plane_manager[channel_id][chip_id][die_id][plane_id].GC_wf;
						delete[] plane_manager[channel_id][chip_id][die_id][plane_id].Data_wf;
						delete[] plane_manager[channel_id][chip_id][die_id][plane_id].Translation_wf;
					}
					delete[] plane_manager[channel_id][chip_id][die_id];
				}
				delete[] plane_manager[channel_id][chip_id];
			}
			delete[] plane_manager[channel_id];
		}
		delete[] plane_manager;
	}

	void Flash_Block_Manager_Base::Set_GC_and_WL_Unit(GC_and_WL_Unit_Base* gcwl)
	{
		this->gc_and_wl_unit = gcwl;
	}

	void Block_Pool_Slot_Type::Update_predicted_worst_fbc()
	{
		predicted_worst_fbc = dynamic_error_state.Maximum_fbc(Read_count, Device_Parameter_Set::ErrorStateModel);
	}

	void Block_Pool_Slot_Type::Record_physical_program(flash_page_ID_type page_id)
	{
		// Allocation registers pages provisionally for preconditioning. Physical
		// completion restamps exposure, unless an overwrite already invalidated it.
		if (page_id < Current_page_write_index
			&& (Invalid_page_bitmap[page_id / 64] & (uint64_t(1) << (page_id % 64))) == 0) {
			if (!readtoll_program_time.empty()) readtoll_program_time[page_id] = Simulator->Time();
			dynamic_error_state.Program(page_id, Read_count, Device_Parameter_Set::ErrorStateModel);
		}
	}

	void Block_Pool_Slot_Type::Erase()
	{
		Current_page_write_index = 0;
		Invalid_page_count = 0;
		Semi_page_count = 0;
		Erase_count++;
		std::fill(readtoll_program_time.begin(), readtoll_program_time.end(), INVALID_TIME_STAMP);
		readtoll_program_origin.clear();
		Read_count = 0;
		dynamic_error_state.Reset(Device_Parameter_Set::ErrorStateModel.initial_fbc);
		predicted_worst_fbc = Device_Parameter_Set::ErrorStateModel.initial_fbc;
		Is_read_refresh = false;
		READTOLL_retention_due = false;
		READTOLL_retention_refresh = false;
		for (unsigned int i = 0; i < Block_Pool_Slot_Type::Page_vector_size; i++) {
			Invalid_page_bitmap[i] = All_VALID_PAGE;
			if(Semi_page_bitmap[i]){
				throw "if(Semi_page_bitmap[i])";
			}
			Semi_page_bitmap[i] = All_VALID_PAGE;
		}
		Stream_id = NO_STREAM;
		Holds_mapping_data = false;
		Erase_transaction = NULL;
		Last_write_time = INVALID_TIME_STAMP;
		Allocation_seq = 0;
		Close_seq = 0;
		Last_invalidation_seq = 0;
		for (unsigned int page_id = 0; page_id < Pages_no_per_block; page_id++) {
			Page_host_write_seq[page_id] = 0;
		}
	}

	Block_Pool_Slot_Type* PlaneBookKeepingType::Get_a_free_block(stream_id_type stream_id, bool for_mapping_data)
	{
		Block_Pool_Slot_Type* new_block = NULL;
		if (Free_block_pool.size() == 0) {
			PRINT_ERROR("Requesting a free block from an empty pool!")
		}
		new_block = (*Free_block_pool.begin()).second;//Assign a new write frontier block
		Free_block_pool.erase(Free_block_pool.begin());
		new_block->Stream_id = stream_id;
		new_block->Last_write_time = Simulator->Time();
		
		new_block->Holds_mapping_data = for_mapping_data;
		new_block->Holds_RAID_data = false;
		Block_usage_history.push(new_block->BlockID);

		return new_block;
	}

	// Reserve exactly the page inspected by the migration scheduler. Ordinary
	// allocation may have advanced a shared frontier during the source read.
	bool Flash_Block_Manager_Base::Reserve_migration_page(stream_id_type stream,
		const NVM::FlashMemory::Physical_Page_Address& target, bool gc_frontier)
	{
		auto* plane = Get_plane_bookkeeping_entry(target);
		auto*& frontier = gc_frontier ? plane->GC_wf[stream] : plane->Data_wf[stream];
		auto* block = frontier;
		if (!block && !plane->Free_block_pool.empty()) block = plane->Free_block_pool.begin()->second;
		if (!block || block->BlockID != target.BlockID || block->Current_page_write_index != target.PageID ||
			target.PageID >= pages_no_per_block || block->Has_ongoing_gc_wl || block->Ongoing_user_program_count ||
			plane->Free_pages_count <= 1) return false;
		if (!frontier) {
			frontier = plane->Get_a_free_block(stream, false);
			Record_block_allocation(frontier);
		}
		++block->Current_page_write_index;
		++plane->Valid_pages_count;
		--plane->Free_pages_count;
		Record_non_host_page_write(block, target.PageID);
		block->Last_write_time = Simulator->Time();
		program_transaction_issued(target);
		if (block->Current_page_write_index == pages_no_per_block) {
			Record_block_close(block);
			frontier = nullptr; // The next ordinary allocation opens its own fresh block.
		}
		plane->Check_bookkeeping_correctness(target);
		return true;
	}
	
	void PlaneBookKeepingType::Check_bookkeeping_correctness(const NVM::FlashMemory::Physical_Page_Address& plane_address)
	{
		if (Total_pages_count != Free_pages_count + Valid_pages_count + Invalid_pages_count) {
			PRINT_ERROR("Inconsistent status in the plane bookkeeping record!")
		}
		if (Free_pages_count == 0) {
			PRINT_ERROR("Plane " << "@" << plane_address.ChannelID << "@" << plane_address.ChipID << "@" << plane_address.DieID << "@" << plane_address.PlaneID << " pool size: " << Get_free_block_pool_size() << " ran out of free pages! Bad resource management! It is not safe to continue simulation!");
		}
	}

	unsigned int PlaneBookKeepingType::Get_free_block_pool_size()
	{
		return (unsigned int)Free_block_pool.size();
	}

	void PlaneBookKeepingType::Add_to_free_block_pool(Block_Pool_Slot_Type* block, bool consider_dynamic_wl)
	{
		if (consider_dynamic_wl) {
			std::pair<unsigned int, Block_Pool_Slot_Type*> entry(block->Erase_count, block);
			Free_block_pool.insert(entry);
		} else {
			std::pair<unsigned int, Block_Pool_Slot_Type*> entry(0, block);
			Free_block_pool.insert(entry);
		}
	}

	unsigned int Flash_Block_Manager_Base::Get_min_max_erase_difference(const NVM::FlashMemory::Physical_Page_Address& plane_address)
	{
		unsigned int min_erased_block = 0;
		unsigned int max_erased_block = 0;
		PlaneBookKeepingType *plane_record = &plane_manager[plane_address.ChannelID][plane_address.ChipID][plane_address.DieID][plane_address.PlaneID];
		for (unsigned int i = 1; i < block_no_per_plane; i++) {
			if (plane_record->Blocks[i].Erase_count > plane_record->Blocks[max_erased_block].Erase_count) {
				max_erased_block = i;
			}
			if (plane_record->Blocks[i].Erase_count < plane_record->Blocks[min_erased_block].Erase_count) {
				min_erased_block = i;
			}
		}

		return  plane_record->Blocks[max_erased_block].Erase_count - plane_record->Blocks[min_erased_block].Erase_count;
	}

	flash_block_ID_type Flash_Block_Manager_Base::Get_coldest_block_id(const NVM::FlashMemory::Physical_Page_Address& plane_address)
	{
		unsigned int min_erased_block = 0;
		PlaneBookKeepingType *plane_record = &plane_manager[plane_address.ChannelID][plane_address.ChipID][plane_address.DieID][plane_address.PlaneID];

		for (unsigned int i = 1; i < block_no_per_plane; i++) {
			if (plane_record->Blocks[i].Erase_count < plane_record->Blocks[min_erased_block].Erase_count) {
				min_erased_block = i;
			}
		}
		
		return min_erased_block;
	}

	PlaneBookKeepingType* Flash_Block_Manager_Base::Get_plane_bookkeeping_entry(const NVM::FlashMemory::Physical_Page_Address& plane_address)
	{
		return &(plane_manager[plane_address.ChannelID][plane_address.ChipID][plane_address.DieID][plane_address.PlaneID]);
	}

	bool Flash_Block_Manager_Base::Block_has_ongoing_gc_wl(const NVM::FlashMemory::Physical_Page_Address& block_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[block_address.ChannelID][block_address.ChipID][block_address.DieID][block_address.PlaneID];
		return plane_record->Blocks[block_address.BlockID].Has_ongoing_gc_wl;
	}
	
	bool Flash_Block_Manager_Base::has_Ongoing_user_program(const NVM::FlashMemory::Physical_Page_Address& block_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[block_address.ChannelID][block_address.ChipID][block_address.DieID][block_address.PlaneID];
		return (plane_record->Blocks[block_address.BlockID].Ongoing_user_program_count == 0);
	}

	bool Flash_Block_Manager_Base::Can_execute_gc_wl(const NVM::FlashMemory::Physical_Page_Address& block_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[block_address.ChannelID][block_address.ChipID][block_address.DieID][block_address.PlaneID];

		if(plane_record->Blocks[block_address.BlockID].Erase_transaction){
			return false;
		}

		return (plane_record->Blocks[block_address.BlockID].Ongoing_user_program_count + plane_record->Blocks[block_address.BlockID].Ongoing_user_read_count == 0);
	}
	
	bool Flash_Block_Manager_Base::Plane_has_ongoing_gc_wl(NVM::FlashMemory::Physical_Page_Address block_address){
		for(int block = 0; block < block_no_per_plane; block++){
			block_address.BlockID = block;
			if(Block_has_ongoing_gc_wl(block_address))
				return true;
		}
		return false;
	}

	void Flash_Block_Manager_Base::GC_WL_started(const NVM::FlashMemory::Physical_Page_Address& block_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[block_address.ChannelID][block_address.ChipID][block_address.DieID][block_address.PlaneID];
		plane_record->Blocks[block_address.BlockID].Has_ongoing_gc_wl = true;
	}
	
	void Flash_Block_Manager_Base::program_transaction_issued(const NVM::FlashMemory::Physical_Page_Address& page_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Blocks[page_address.BlockID].Ongoing_user_program_count++;
	}
	
	void Flash_Block_Manager_Base::Read_transaction_issued(const NVM::FlashMemory::Physical_Page_Address& page_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Blocks[page_address.BlockID].Ongoing_user_read_count++;
	}

	void Flash_Block_Manager_Base::Program_transaction_serviced(const NVM::FlashMemory::Physical_Page_Address& page_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Blocks[page_address.BlockID].Ongoing_user_program_count--;
		if(plane_record->Blocks[page_address.BlockID].Ongoing_user_program_count < 0){
			throw "plane_record->Blocks[page_address.BlockID].Ongoing_user_program_count < 0";
		}
	}

	void Flash_Block_Manager_Base::Read_transaction_serviced(const NVM::FlashMemory::Physical_Page_Address& page_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		plane_record->Blocks[page_address.BlockID].Ongoing_user_read_count--;
	}
	
	bool Flash_Block_Manager_Base::Is_having_ongoing_program(const NVM::FlashMemory::Physical_Page_Address& block_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[block_address.ChannelID][block_address.ChipID][block_address.DieID][block_address.PlaneID];
		return plane_record->Blocks[block_address.BlockID].Ongoing_user_program_count > 0;
	}

	void Flash_Block_Manager_Base::GC_WL_finished(const NVM::FlashMemory::Physical_Page_Address& block_address)
	{
		PlaneBookKeepingType *plane_record = &plane_manager[block_address.ChannelID][block_address.ChipID][block_address.DieID][block_address.PlaneID];
		plane_record->Blocks[block_address.BlockID].Has_ongoing_gc_wl = false;
	}

	void Flash_Block_Manager_Base::Insemilate_page_in_block(const stream_id_type stream_id, const NVM::FlashMemory::Physical_Page_Address& page_address){
		PlaneBookKeepingType* plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		if(plane_record->Blocks[page_address.BlockID].Semi_page_bitmap[page_address.PageID / 64] & (((uint64_t)0x1) << (page_address.PageID % 64))){
			plane_record->Blocks[page_address.BlockID].Semi_page_bitmap[page_address.PageID / 64] &= (~(((uint64_t)0x1) << (page_address.PageID % 64)));
			plane_record->Blocks[page_address.BlockID].Semi_page_count--;
			if (!plane_record->Blocks[page_address.BlockID].Holds_RAID_data && plane_record->Blocks[page_address.BlockID].Stream_id != stream_id) {
				PRINT_ERROR("Inconsistent status in the Insemilate_page_in_block function! The accessed block is not allocated to stream " << stream_id <<" " <<plane_record->Blocks[page_address.BlockID].Stream_id)
			}
			if(plane_record->Blocks[page_address.BlockID].Semi_page_bitmap[page_address.PageID / 64] & (((uint64_t)0x1) << (page_address.PageID % 64))){
				throw "Insemilate_page_in_block fail!!";
			}
		}else{
			throw "plane_record->Blocks[page_address.BlockID].Semi_page_bitmap[page_address.PageID / 64] & ((uint64_t)0x1) << (page_address.PageID % 64";
		}
	}
	void Flash_Block_Manager_Base::Semilate_page_in_block(const stream_id_type stream_id, const NVM::FlashMemory::Physical_Page_Address& page_address){
		PlaneBookKeepingType* plane_record = &plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID];
		if (!plane_record->Blocks[page_address.BlockID].Holds_RAID_data && plane_record->Blocks[page_address.BlockID].Stream_id != stream_id) {
			PRINT_ERROR("Inconsistent status in the Semilate_page_in_block function! The accessed block is not allocated to stream " << stream_id <<" " <<plane_record->Blocks[page_address.BlockID].Stream_id)
		}
		plane_record->Blocks[page_address.BlockID].Semi_page_count++;
		plane_record->Blocks[page_address.BlockID].Semi_page_bitmap[page_address.PageID / 64] |= (((uint64_t)0x1) << (page_address.PageID % 64));
	}

	bool Flash_Block_Manager_Base::Is_page_Semil(Block_Pool_Slot_Type* block, flash_page_ID_type page_id){
		if ((block->Semi_page_bitmap[page_id / 64] & (((uint64_t)1) << (page_id % 64))) == 0) {
			return false;
		}
		return true;
	}

	bool Flash_Block_Manager_Base::Is_page_valid(Block_Pool_Slot_Type* block, flash_page_ID_type page_id)
	{
		if ((block->Invalid_page_bitmap[page_id / 64] & (((uint64_t)1) << (page_id % 64))) == 0) {
			return true;
		}
		return false;
	}

	uint64_t Flash_Block_Manager_Base::Get_global_host_page_write_seq() const
	{
		return global_host_page_write_seq;
	}

	uint64_t Flash_Block_Manager_Base::Get_page_host_write_seq(const NVM::FlashMemory::Physical_Page_Address& page_address) const
	{
		return plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID]
			.Blocks[page_address.BlockID].Page_host_write_seq[page_address.PageID];
	}

	void Flash_Block_Manager_Base::Set_page_host_write_seq(const NVM::FlashMemory::Physical_Page_Address& page_address, uint64_t host_write_seq)
	{
		plane_manager[page_address.ChannelID][page_address.ChipID][page_address.DieID][page_address.PlaneID]
			.Blocks[page_address.BlockID].Page_host_write_seq[page_address.PageID] = host_write_seq;
	}

	void Flash_Block_Manager_Base::Record_block_allocation(Block_Pool_Slot_Type* block)
	{
		block->Allocation_seq = global_host_page_write_seq;
		block->Close_seq = 0;
		block->Last_invalidation_seq = 0;
	}

	void Flash_Block_Manager_Base::Record_block_close(Block_Pool_Slot_Type* block)
	{
		block->Close_seq = global_host_page_write_seq;
	}

	void Flash_Block_Manager_Base::Record_host_page_write(Block_Pool_Slot_Type* block, flash_page_ID_type page_id)
	{
		global_host_page_write_seq++;
		block->Page_host_write_seq[page_id] = global_host_page_write_seq;
		// Physical completion resets this provisional origin; preconditioning has no callback.
		block->dynamic_error_state.Program(page_id, block->Read_count, Device_Parameter_Set::ErrorStateModel);
	}

	void Flash_Block_Manager_Base::Record_non_host_page_write(Block_Pool_Slot_Type* block, flash_page_ID_type page_id)
	{
		block->Page_host_write_seq[page_id] = global_host_page_write_seq;
		// Physical completion resets this provisional origin; preconditioning has no callback.
		if (!readtoll::readonly_measurement())
			block->dynamic_error_state.Program(page_id, block->Read_count, Device_Parameter_Set::ErrorStateModel);
	}
}
