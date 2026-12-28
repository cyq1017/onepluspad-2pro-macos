// SPDX-License-Identifier: BSD-2-Clause-Patent
#pragma once
#include <IOKit/IOService.h>
#include "BatteryWire.h"
#include "ChargeContract.h"
#include "PowerSourceMap.h"
namespace erhaipower {
bool publish(IOService *owner, const PbmState &battery, const Sm8750ChargeContract &contract,
             const ChargeView &view, uint64_t now);
void invalidate();
void wake();
}
