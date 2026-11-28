// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include "ThorActiveTcs.h"

// Called under the same powerLock, using the same sender as APSS writes.
// An ARC resource returns this DRV's own active corner in the response word.
template<class Io>
const char *thorAdspArcRead(ThorActiveTcs &sender, Io &io, uint32_t address, uint32_t &corner)
{
    if (!address || (address & 3)) return "invalid-arc-address";
    uint32_t value = 0;
    const char *error = sender.transfer(io,address,0,&value);
    if (error) return error;
    if (value > 15) return "invalid-arc-response";
    corner = value;
    return nullptr;
}

// Caller has identified the board's dedicated lcx.lvl or lmx.lvl resource
// under powerLock. Its unconfirmed write must never stall unrelated votes.
template<class Io>
const char *thorAdspArcWrite(ThorActiveTcs &sender, Io &io, uint32_t address, uint32_t corner)
{
    if (!address || (address & 3)) return "invalid-arc-address";
    if (corner > 15) return "invalid-arc-corner";
    return sender.transfer(io,address,corner,nullptr,true);
}
