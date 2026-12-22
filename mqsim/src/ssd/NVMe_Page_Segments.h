#pragma once
#include "SSD_Defs.h"
#include <algorithm>

namespace SSD_Components {
inline LHA_type nvme_command_lba(uint32_t low, uint32_t high)
{
    return (LHA_type(high) << 31) | LHA_type(low);
}
inline unsigned nvme_command_sectors(uint32_t word)
{
    return word & 0xffffu;
}

// Called by both the controller and the observational initialization audit.
// The device folds an out-of-range LSA at each segment using end-start,
// even when the previous segment ended exactly at the stream boundary.
template<class Consume>
void for_each_nvme_page(LHA_type lsa, unsigned sectors, LHA_type start, LHA_type end,
                        unsigned sectors_per_page, Consume consume)
{
    while (sectors) {
        if (lsa < start || lsa > end) lsa = start + lsa % (end - start);
        const LHA_type internal = lsa - start;
        const unsigned n = std::min(sectors, sectors_per_page - unsigned(lsa % sectors_per_page));
        const page_status_type mask = n == 64 ? ~page_status_type(0) : (page_status_type(1) << n) - 1;
        consume(internal / sectors_per_page, mask << (internal % sectors_per_page), n);
        lsa += n;
        sectors -= n;
    }
}
}
