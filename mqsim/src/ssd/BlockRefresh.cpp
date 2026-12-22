#include "BlockLifetime.h"
#include "GC_and_WL_Unit_Base.h"
#include "Address_Mapping_Unit_Page_Level.h"
#include "RetentionClock.h"
#include "RetentionAlarms.h"
#include "../exec/Device_Parameter_Set.h"
#include <algorithm>
#include <cmath>
#include <limits>
namespace SSD_Components {
namespace {
using Address = NVM::FlashMemory::Physical_Page_Address;
double now_hours() { return readtoll::elapsed_bake_hours(Simulator->Time()); }
struct Runtime {
    bool initialized = false, clock_ready = false, arrivals = false, immediate = false;
    sim_time_type round_end = 0;
    MQSimEngine::Sim_Event* timer = nullptr;
    readtoll::BlockAlarms<PPA_type> hard_alarms;
    std::map<PPA_type, unsigned> prefilled_extent;
};
Runtime state;

unsigned wear(const Block_Pool_Slot_Type& block)
{
    return block.Erase_count + (Device_Parameter_Set::ReadTollInitialBlockPE.empty() ? Device_Parameter_Set::ReadTollInitialPE : 0);
}

double program_hours(const Block_Pool_Slot_Type& block, PPA_type id, unsigned page)
{
    const auto stamp = block.readtoll_program_time.at(page);
    if (stamp != INVALID_TIME_STAMP) return readtoll::elapsed_bake_hours(stamp);
    const auto initial = state.prefilled_extent.find(id);
    return initial != state.prefilled_extent.end() && page < initial->second
        ? -Device_Parameter_Set::ReadTollInitialBakeHours : readtoll::retention::infinity();
}

double earliest_block_deadline(Flash_Block_Manager_Base* manager, Block_Pool_Slot_Type& block, PPA_type id)
{
    return readtoll::retention::earliest_valid_page_deadline(block.Current_page_write_index, readtoll::retention::layer_lifetimes(wear(block)),
        [&](unsigned page) { return manager->Is_page_valid(&block,page); },
        [&](unsigned page) { return program_hours(block,id,page); },
        [&](unsigned page) { return block.dynamic_error_state.page_to_wordline.at(page); });
}

void arm_timer_ns(sim_time_type time,MQSimEngine::Sim_Object* object)
{
    if (!state.arrivals || time>state.round_end) return;
    if (state.timer && state.timer->Fire_time <= time) return;
    if (state.timer) Simulator->Ignore_sim_event(state.timer);
    state.timer = Simulator->Register_sim_event(time, object, nullptr, 2);
}

void schedule_at(double when, MQSimEngine::Sim_Object* object)
{
    const double ns_per_hour = readtoll::ns_per_bake_hour();
    if (!state.arrivals || !std::isfinite(when) || when > readtoll::elapsed_bake_hours(state.round_end)) return;
    const auto now = Simulator->Time();
    const long double target = std::ceil(static_cast<long double>(when) * ns_per_hour);
    if (target > state.round_end) return;
    auto time = target <= now ? now : static_cast<sim_time_type>(target);
    // When floating-point division still rounds below a boundary, advance to
    // a representable bake-hour clock instead of rescheduling at the same ns.
    if (readtoll::elapsed_bake_hours(time) < when) {
        const long double next = std::ceil(std::nextafter(when, readtoll::retention::infinity()) * ns_per_hour);
        if (next > state.round_end) return;
        time = static_cast<sim_time_type>(next);
    }
    arm_timer_ns(time,object);
}
}

void GC_and_WL_Unit_Base::begin_retention_round(sim_time_type end)
{
    auto& gc = *_my_instance;
    state.arrivals = true;
    state.round_end = end;
    if (!state.initialized) {
        state.clock_ready = true;
        for (unsigned c = 0; c < gc.channel_count; ++c)
        for (unsigned h = 0; h < gc.chip_no_per_channel; ++h)
        for (unsigned d = 0; d < gc.die_no_per_chip; ++d)
        for (unsigned p = 0; p < gc.plane_no_per_die; ++p)
        for (unsigned b = 0; b < gc.block_no_per_plane; ++b)
            gc.update_retention_alarm(Address(c,h,d,p,b), false);
        state.initialized = true;
    }
    wake_retention();
}

void GC_and_WL_Unit_Base::end_retention_arrivals()
{
    state.arrivals = false;
}

void GC_and_WL_Unit_Base::wake_retention()
{
    if (!state.initialized || state.immediate || !state.arrivals) return;
    const double earliest = state.hard_alarms.next();
    if (earliest > now_hours()) {
        schedule_at(earliest, _my_instance);
        return;
    }
    state.immediate = true;
    Simulator->Register_sim_event(Simulator->Time(), _my_instance, nullptr, 1);
}

void GC_and_WL_Unit_Base::update_retention_alarm(Address addr, bool erased)
{
    if (!state.clock_ready) return;
    addr.PageID = 0;
    const auto id = address_mapping_unit->Convert_address_to_ppa(addr);
    if (erased) {
        state.hard_alarms.forget(id);
        state.prefilled_extent.erase(id);
        return;
    }
    auto& block = block_manager->Get_plane_bookkeeping_entry(addr)->Blocks[addr.BlockID];
    if (block.Holds_mapping_data || block.Holds_RAID_data ||
        block.Stream_id == NO_STREAM || block.Current_page_write_index == block.Invalid_page_count) return;
    if (!state.initialized) state.prefilled_extent[id] = block.Current_page_write_index;
    const double programmed = state.initialized ? now_hours() : -Device_Parameter_Set::ReadTollInitialBakeHours;
    const double lower_bound = programmed + readtoll::retention::weakest_deadline_hours(wear(block));
    if (!block.READTOLL_retention_due)
        state.hard_alarms.arm(id,block.Erase_count,lower_bound);
}

double GC_and_WL_Unit_Base::block_expiry(Address addr)
{
    addr.PageID = 0;
    const auto id = address_mapping_unit->Convert_address_to_ppa(addr);
    auto& block = block_manager->Get_plane_bookkeeping_entry(addr)->Blocks[addr.BlockID];
    return earliest_block_deadline(block_manager,block,id);
}

bool GC_and_WL_Unit_Base::retention_due_now(Address addr)
{
    addr.PageID = 0;
    const double due_at = block_expiry(addr);
    if (due_at <= now_hours()) return true;
    const auto& block = block_manager->Get_plane_bookkeeping_entry(addr)->Blocks[addr.BlockID];
    state.hard_alarms.arm(address_mapping_unit->Convert_address_to_ppa(addr),block.Erase_count,due_at);
    return false;
}

void GC_and_WL_Unit_Base::retention_source_moved(Address source)
{
    // Only called after a ReadToll program commits the new mapping and invalidates
    // the old page. Invalidation keeps its program timestamp until block erase.
    const unsigned moved = source.PageID;
    source.PageID = 0;
    auto* plane = block_manager->Get_plane_bookkeeping_entry(source);
    auto& block = plane->Blocks[source.BlockID];
    const auto id = address_mapping_unit->Convert_address_to_ppa(source);
    const auto stamp = program_hours(block,id,moved);
    const double old_due = stamp + readtoll::retention::layer_deadline_hours(wear(block),block.dynamic_error_state.page_to_wordline.at(moved));
    if (!std::isfinite(old_due)) return;
    const double remaining_due = earliest_block_deadline(block_manager,block,id);
    if (old_due >= remaining_due) return; // Another valid page has an equal or earlier deadline.
    if (block.Has_ongoing_gc_wl) return;
    state.hard_alarms.forget(id);
    if (block.READTOLL_retention_due && remaining_due > now_hours()) {
        block.READTOLL_retention_due = false;
        if (!block.Read_refresh_threshold || block.Read_count < block.Read_refresh_threshold)
            plane->READTOLL_due_refresh.erase(source.BlockID);
    }
    if (!block.READTOLL_retention_due) state.hard_alarms.arm(id,block.Erase_count,remaining_due);
}

void GC_and_WL_Unit_Base::dispatch_retention(MQSimEngine::Sim_Event* event)
{
    if (event->Type == 2) state.timer = nullptr;
    else state.immediate = false;
    auto* mapping = static_cast<Address_Mapping_Unit_Page_Level*>(address_mapping_unit);
    const double now = now_hours();
    // Reserve genuinely overdue blocks before admitting another proactive page
    // from the same plane at this timestamp. A physical copy already issued
    // retains its pins until commit; its completion retries the pending block.
    readtoll::BlockAlarms<PPA_type>::Fired fired{};
    while (state.arrivals && state.hard_alarms.take(now,fired)) {
        auto addr = mapping->Convert_ppa_to_address(fired.block);
        auto* plane = block_manager->Get_plane_bookkeeping_entry(addr);
        auto& block = plane->Blocks[addr.BlockID];
        if (fired.generation != block.Erase_count || block.READTOLL_retention_due || block.Has_ongoing_gc_wl ||
            block.Current_page_write_index == block.Invalid_page_count) continue;
        const double expires = block_expiry(addr);
        const auto action = readtoll::hard_refresh_action(expires,now,plane->READTOLL_active_moves != 0 || block.READTOLL_migration_pins != 0);
        if (action == readtoll::HardRefreshAction::Rearm) {
            state.hard_alarms.arm(fired.block,block.Erase_count,expires);
            continue;
        }
        block.READTOLL_retention_due = true;
        plane->READTOLL_due_refresh.insert(addr.BlockID);
        if (action == readtoll::HardRefreshAction::Start) Check_gc_required(plane->Get_free_block_pool_size(), addr);
    }

    schedule_at(state.hard_alarms.next(), this);
}
} // namespace SSD_Components
