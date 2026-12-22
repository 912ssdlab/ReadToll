#include "GC_and_WL_Unit_Base.h"
#include "Address_Mapping_Unit_Page_Level.h"
#include "MigrationController.h"
#include "MigrationPolicy.h"
#include "Retention.h"
#include "RetentionClock.h"
#include "ReplayPhase.h"
#include "../exec/Device_Parameter_Set.h"
#include <algorithm>
#include <stdexcept>

namespace SSD_Components {
namespace {
using Address = NVM::FlashMemory::Physical_Page_Address;

bool same_plane(const Address& a, const Address& b)
{
	return a.ChannelID == b.ChannelID && a.ChipID == b.ChipID && a.DieID == b.DieID && a.PlaneID == b.PlaneID;
}

double age_hours(const Block_Pool_Slot_Type& block, flash_page_ID_type page)
{
	const auto stamp = block.readtoll_program_time.at(page);
	const double hours = readtoll::physical_page_age_hours(Simulator->Time(), stamp, Device_Parameter_Set::ReadTollInitialBakeHours);
	return std::min(18.0, hours);
}

unsigned wear(const Block_Pool_Slot_Type& block)
{
	return block.Erase_count + (Device_Parameter_Set::ReadTollInitialBlockPE.empty() ? Device_Parameter_Set::ReadTollInitialPE : 0);
}

readtoll::ReadEstimate estimate(unsigned pe, double hours, unsigned layer)
{
    return readtoll::estimate_read(pe, hours, layer);
}
}

ReadTollMigrationTotals GC_and_WL_Unit_Base::READTOLL_migration_totals()
{
	return _my_instance->readtoll_totals;
}

bool GC_and_WL_Unit_Base::readtoll_resolve(unsigned stream, LPA_type lpa, readtoll::MigrationLocation& out)
{
	auto* mapping = dynamic_cast<Address_Mapping_Unit_Page_Level*>(address_mapping_unit);
	page_status_type written;
	if (!mapping || !mapping->Inspect_initialized_data_page(stream, lpa, written) || !written) return false;
	const auto ppa = mapping->domains[stream]->GlobalMappingTable[lpa].PPA;
	const auto addr = mapping->Convert_ppa_to_address(ppa);
	const auto& block = block_manager->Get_plane_bookkeeping_entry(addr)->Blocks[addr.BlockID];
	const auto layer = block.dynamic_error_state.page_to_wordline.at(addr.PageID);
	const auto pe = wear(block);
	const double hours = age_hours(block, addr.PageID);
	auto& policy = readtoll::migration_policy();
	out.ppa = ppa;
	out.quartile = policy.quartile(pe, hours, layer);
	out.model_extra_us = estimate(pe, hours, layer).extra_us;
	const double next_hours = std::min(18.0, hours + readtoll::elapsed_bake_hours(policy.last_window_duration_ns()));
	out.next_extra_us = estimate(pe, next_hours, layer).extra_us;
	return true;
}

void GC_and_WL_Unit_Base::READTOLL_dispatch_migrations()
{
	auto& policy = readtoll::migration_policy();
	if (!_my_instance || !policy.enabled()) return;
	policy.dispatch(Simulator->Time(), [](const readtoll::MigrationCandidate& candidate) {
		return _my_instance->readtoll_start_move(candidate);
	});
}

readtoll::DispatchResult GC_and_WL_Unit_Base::readtoll_start_move(const readtoll::MigrationCandidate& candidate)
{
	using Result = readtoll::DispatchResult;
	auto* mapping = dynamic_cast<Address_Mapping_Unit_Page_Level*>(address_mapping_unit);
	page_status_type written;
	if (!mapping || !mapping->Inspect_initialized_data_page(candidate.stream, candidate.lpa, written))
		return Result::Stale;
	auto* domain = mapping->domains[candidate.stream];
	if (!written || domain->GlobalMappingTable[candidate.lpa].PPA != candidate.ppa) return Result::Stale;
	const auto source = mapping->Convert_ppa_to_address(candidate.ppa);
	if (!candidate.urgent && !tsu->migration_source_idle(source)) return Result::Busy;
	auto* source_plane = block_manager->Get_plane_bookkeeping_entry(source);
	if (!source_plane->Ongoing_erase_operations.empty() || !source_plane->READTOLL_due_refresh.empty()) return Result::Busy;
	auto& src = source_plane->Blocks[source.BlockID];
	if (src.Has_ongoing_gc_wl || src.READTOLL_migration_pins || src.Ongoing_user_program_count ||
		domain->Locked_LPAs.count(candidate.lpa)) return Result::Busy;
	auto plane_in_use = [this](const Address& pos) {
		for (const auto& entry : readtoll_moves)
			if (same_plane(entry.second.source, pos) || same_plane(entry.second.destination, pos)) return true;
		return false;
	};
	if (plane_in_use(source)) return Result::Busy;
	const auto hours = age_hours(src, source.PageID);
	const auto layer = src.dynamic_error_state.page_to_wordline.at(source.PageID);
	if (readtoll::migration_policy().quartile(wear(src), hours, layer) < 3) return Result::Stale;

    {
		// Ordinary page-level refresh copies within the source plane into this
		// stream's GC write frontier. Its position is independent of layer RBER.
		auto* plane = source_plane;
		readtoll::count_migration_frontier();
		if (!plane->Ongoing_erase_operations.empty()) return Result::Busy;
		if (plane->Free_pages_count <= 1) return Result::NoDestination;
		auto* target = plane->GC_wf[candidate.stream];
		if (!target) {
			if (plane->Get_free_block_pool_size() <= block_pool_gc_hard_threshold) return Result::NoDestination;
			target = plane->Free_block_pool.begin()->second;
		}
		if (target == &src || target->Current_page_write_index >= pages_no_per_block) return Result::NoDestination;
		if (target->Has_ongoing_gc_wl || target->READTOLL_migration_pins || target->Ongoing_user_program_count) return Result::Busy;
		auto destination = source;
		destination.BlockID = target->BlockID;
		destination.PageID = target->Current_page_write_index;
        return readtoll_issue_move(candidate, source, destination, true, written);
    }
}

readtoll::DispatchResult GC_and_WL_Unit_Base::readtoll_issue_move(const readtoll::MigrationCandidate& candidate,
	const Address& source, const Address& destination, bool gc_frontier, page_status_type written)
{
	using Result = readtoll::DispatchResult;
	const auto key = std::make_pair(static_cast<stream_id_type>(candidate.stream), static_cast<LPA_type>(candidate.lpa));
	const MigrationMove move{source, destination, candidate.ppa, candidate.urgent, gc_frontier};
	if (!readtoll_moves.emplace(key, move).second) return Result::Busy;
	++block_manager->Get_plane_bookkeeping_entry(source)->READTOLL_active_moves;
	if (!same_plane(source, destination)) ++block_manager->Get_plane_bookkeeping_entry(destination)->READTOLL_active_moves;
	++block_manager->Get_plane_bookkeeping_entry(source)->Blocks[source.BlockID].READTOLL_migration_pins;
	++block_manager->Get_plane_bookkeeping_entry(destination)->Blocks[destination.BlockID].READTOLL_migration_pins;
	++readtoll_totals.inflight;
	readtoll_totals.peak_inflight = std::max(readtoll_totals.peak_inflight, readtoll_totals.inflight);
	block_manager->Read_transaction_issued(source);
	auto* read = new NVM_Transaction_Flash_RD(Transaction_Source_Type::GC_WL, candidate.stream,
		sector_no_per_page * SECTOR_SIZE_IN_BYTE, candidate.lpa, candidate.ppa, source, nullptr, 0, nullptr,
		written, INVALID_TIME_STAMP);
	read->Physical_address_determined = true;
	read->Is_readtoll_migration = true;
	read->Is_readtoll_migration_urgent = candidate.urgent;
	auto submit = [this, read]() {
		tsu->Prepare_for_transaction_submit();
		tsu->Submit_transaction(read);
		tsu->Schedule();
	};
    readtoll::after_migration_selection(submit);
	return Result::Started;
}

void GC_and_WL_Unit_Base::readtoll_move_completed(NVM_Transaction_Flash* tr)
{
	auto it = readtoll_moves.find(std::make_pair(tr->Stream_id, tr->LPA));
	if (it == readtoll_moves.end()) throw std::logic_error("ReadToll completed an unknown migration transaction");
	auto move = it->second;
	auto* mapping = static_cast<Address_Mapping_Unit_Page_Level*>(address_mapping_unit);
	auto* domain = mapping->domains[tr->Stream_id];
	page_status_type written;
	const bool current = mapping->Inspect_initialized_data_page(tr->Stream_id, tr->LPA, written) &&
		domain->GlobalMappingTable[tr->LPA].PPA == move.source_ppa;
	bool committed = false;
	if (tr->Type == Transaction_Type::READ) {
		auto* read = static_cast<NVM_Transaction_Flash_RD*>(tr);
		block_manager->Read_transaction_serviced(move.source);
		++readtoll_totals.reads;
		readtoll_totals.read_bytes += read->Data_and_metadata_size_in_byte;
		readtoll_totals.source_ldpc_ns += read->readtoll_ldpc_applied_ns;
		readtoll_totals.read_array_ns += read->retry_base_read_time * read->read_service_pass_count + read->readtoll_ldpc_applied_ns;
		if (current && block_manager->Reserve_migration_page(tr->Stream_id, move.destination, move.gc_frontier)) {
			auto* write = new NVM_Transaction_Flash_WR(Transaction_Source_Type::GC_WL, tr->Stream_id,
				sector_no_per_page * SECTOR_SIZE_IN_BYTE, tr->LPA, mapping->Convert_address_to_ppa(move.destination),
				move.destination, nullptr, read->Content, nullptr, written, read->DataTimeStamp);
			write->Physical_address_determined = true;
			write->Is_readtoll_migration = true;
			write->Is_readtoll_migration_urgent = move.urgent;
			tsu->Prepare_for_transaction_submit();
			tsu->Submit_transaction(write);
			tsu->Schedule();
			return;
		}
	} else if (tr->Type == Transaction_Type::WRITE) {
		if (!move.gc_frontier || !same_plane(move.source, tr->Address) ||
			move.source.BlockID == tr->Address.BlockID ||
			mapping->Convert_address_to_ppa(tr->Address) != mapping->Convert_address_to_ppa(move.destination) ||
			tr->PPA != mapping->Convert_address_to_ppa(tr->Address))
			throw std::logic_error("ReadToll cross-block program did not complete at its reserved GC frontier page");
		++readtoll_totals.writes;
		readtoll_totals.write_bytes += tr->Data_and_metadata_size_in_byte;
		readtoll_totals.program_array_ns += tr->STAT_execution_time;
		// Copy the logical version and publish the new mapping only after program
		// completion. Reads issued earlier on the old PPA may complete normally.
		if (current) {
			block_manager->Set_page_host_write_seq(move.destination, block_manager->Get_page_host_write_seq(move.source));
			domain->Update_mapping_info(mapping->ideal_mapping_table, tr->Stream_id, tr->LPA, tr->PPA, written);
			if (mapping->ideal_mapping_table && domain->CMT->Exists(tr->Stream_id, tr->LPA))
				domain->CMT->Update_mapping_info(tr->Stream_id, tr->LPA, tr->PPA, written);
			block_manager->Invalidate_page_in_block(tr->Stream_id, move.source);
			committed = true;
			retention_source_moved(move.source);
			++readtoll_totals.cross_block_committed;
			++readtoll_totals.sequential_gc_frontier_committed;
		} else {
			block_manager->Invalidate_page_in_block(tr->Stream_id, move.destination);
		}
		block_manager->Program_transaction_serviced(move.destination);
	} else {
		throw std::logic_error("Unexpected ReadToll migration erase");
	}
	--block_manager->Get_plane_bookkeeping_entry(move.source)->Blocks[move.source.BlockID].READTOLL_migration_pins;
	--block_manager->Get_plane_bookkeeping_entry(move.destination)->Blocks[move.destination.BlockID].READTOLL_migration_pins;
	readtoll_moves.erase(it);
	--readtoll_totals.inflight;
	if (committed) ++readtoll_totals.committed;
	else ++readtoll_totals.aborted;
    readtoll::migration_policy().finish(tr->Stream_id, tr->LPA, move.source_ppa, committed);
	auto* src_plane = block_manager->Get_plane_bookkeeping_entry(move.source);
	auto* dst_plane = block_manager->Get_plane_bookkeeping_entry(move.destination);
	--src_plane->READTOLL_active_moves;
	if (src_plane != dst_plane) --dst_plane->READTOLL_active_moves;
	// The source read can cross the refresh threshold while pinned; the
	// destination append can cross the free-block water mark.
	Check_gc_required(src_plane->Get_free_block_pool_size(), move.source);
	if (src_plane != dst_plane) Check_gc_required(dst_plane->Get_free_block_pool_size(), move.destination);
	readtoll::request_migration_dispatch();
	wake_retention();
}
}
