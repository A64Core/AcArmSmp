/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <IOKit/IOService.h>

struct ml_processor_info;

/*
 * Minimal ABI bridge for XNU's built-in IOPMGR base class.
 * Virtual method order and parameter types must match com.apple.kernel's
 * __ZTV6IOPMGR (slots 274..282, vtable offsets +0x880..+0x8C0) so that
 * ARM64e PAC vtable discriminators match kernel callers.
 */
class IOPMGR : public IOService {
  OSDeclareAbstractStructors (IOPMGR);

public:
  virtual void enableCPUCore (unsigned int cpu_id, unsigned long long entry_pa); // +0x880
  virtual void enableCPUCore (unsigned int cpu_id);                              // +0x888
  virtual void disableCPUCore (unsigned int cpu_id)            = 0;              // +0x890
  virtual void enableCPUCluster (unsigned int cluster_id)      = 0;              // +0x898
  virtual void disableCPUCluster (unsigned int cluster_id)     = 0;              // +0x8A0
  virtual void initCPUIdle (ml_processor_info *processor_info) = 0;              // +0x8A8
  virtual void enterCPUIdle (unsigned long long *idle_time)    = 0;              // +0x8B0
  virtual void exitCPUIdle (unsigned long long *idle_time)     = 0;              // +0x8B8
  virtual void updateCPUIdle (unsigned long long *idle_time)   = 0;              // +0x8C0
};

static_assert (sizeof (IOPMGR) == 0x88, "IOPMGR size mismatch");
