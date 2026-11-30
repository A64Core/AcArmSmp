/*
 * Copyright (c) 2026, A64Core Contributors. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IONotifier.h>
#include <IOKit/IOService.h>
#include <string.h>

#include "IOPMGRBridge.hpp"

extern "C" {
const void *ml_get_topology_info (void);
void        sched_perfcontrol_edge_matrix_get (uint64_t *edge_matrix, const uint8_t *edge_request, uint64_t flags,
                                               uint64_t num_clusters);
void sched_perfcontrol_edge_matrix_by_qos_set (const uint64_t *edge_matrix, const uint8_t *edge_changes, uint64_t flags,
                                               uint64_t num_clusters);
}

static constexpr uint32_t kVsmpRegInfo       = 0x00u;
static constexpr uint32_t kVsmpRegOnline     = 0x04u;
static constexpr uint32_t kVsmpRegCpuOn      = 0x08u;
static constexpr uint32_t kVsmpRegLastStatus = 0x0Cu;
static constexpr uint32_t kVsmpMagic         = 0x534D50u;   /* "SMP" in [31:8] */
static constexpr uint32_t kFourccCore        = 0x436F7265u; /* 'Core' */
static constexpr int32_t  kPsciAlreadyOn     = -4;

/* XNU ml_topology_info_t::num_clusters byte offset. */
static constexpr size_t kTopoNumClustersOffset = 12u;

/* XNU sched_perfcontrol_edge_matrix_by_qos_set 10-slot per-(src,dst) QoS layout. */
static constexpr uint32_t kEdgeQosSlots    = 10u;
static constexpr uint32_t kSlotSharedRsrc  = 3u;
static constexpr uint32_t kSlotBg          = 4u;
static constexpr uint32_t kSlotUt          = 5u;
static constexpr uint32_t kSlotDf          = 6u;
static constexpr uint32_t kSlotFg          = 7u;
static constexpr uint32_t kSlotFixpri      = 8u;
static constexpr uint32_t kSlotIn          = 9u;
static constexpr uint64_t kEdgeDisabled    = 0ULL;
static constexpr uint64_t kEdgeMigratable  = (1ULL << 0);
static constexpr uint64_t kEdgeStealable   = (1ULL << 1);
static constexpr uint64_t kEdgeActiveFlags = kEdgeMigratable | kEdgeStealable;

/* Generic post-SMP MMIO register initialization record (ADT "perf-init-ops"). */
struct PerfInitOp {
  uint64_t physAddr;
  uint32_t mask;
  uint32_t value;
};
static_assert (sizeof (PerfInitOp) == 16u, "PerfInitOp must be 16 bytes");
static constexpr uint32_t kMaxPerfInitOps = 64u;
static constexpr uint64_t kMmioPageSize   = 0x4000ULL;
static constexpr uint64_t kMmioPageMask   = kMmioPageSize - 1ULL;

static inline constexpr uint64_t
makeSchedEdge (uint32_t weight)
{
  return (((uint64_t)weight) << 32) | kEdgeActiveFlags;
}

class AcArmSmp : public IOPMGR {
  OSDeclareDefaultStructors (AcArmSmp);

public:
  bool     start (IOService *provider) override;
  void     stop (IOService *provider) override;
  void     free () override;
  IOReturn callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                 void *param3, void *param4) override;

  /* IOPMGR SMP core/cluster and idle callbacks. */
  void enableCPUCore (unsigned int cpu_id, unsigned long long entry_pa) override;
  void enableCPUCore (unsigned int cpu_id) override;
  void disableCPUCore (unsigned int cpu_id) override;
  void enableCPUCluster (unsigned int cluster_id) override;
  void disableCPUCluster (unsigned int cluster_id) override;
  void initCPUIdle (ml_processor_info *processor_info) override;
  void enterCPUIdle (unsigned long long *idle_time) override;
  void exitCPUIdle (unsigned long long *idle_time) override;
  void updateCPUIdle (unsigned long long *idle_time) override;

private:
  IOService        *mProvider;
  IOMemoryMap      *mMap;
  volatile uint8_t *mBase;
  IOLock           *mLock;
  const OSSymbol   *mCallFuncSym;
  IONotifier       *mCpuInitNotifier;
  uint32_t          mEdgeConfigured;

  static bool cpuInitNotificationHandler (void *target, void *refCon, IOService *newService, IONotifier *notifier);

  uint32_t readReg32 (uint32_t offset);
  void     writeReg32 (uint32_t offset, uint32_t value);
  int32_t  startCpuCore (uint32_t cpuIdx);
  void     configureHeterogeneousEdges ();
  void     applyPerfInitOps ();
};

OSDefineMetaClassAndStructors (AcArmSmp, IOPMGR);

uint32_t
AcArmSmp::readReg32 (uint32_t offset)
{
  uint32_t value = *(volatile uint32_t *)(mBase + offset);
  __asm__ volatile ("dsb ld" ::: "memory");
  return value;
}

void
AcArmSmp::writeReg32 (uint32_t offset, uint32_t value)
{
  __asm__ volatile ("dsb st" ::: "memory");
  *(volatile uint32_t *)(mBase + offset) = value;
  __asm__ volatile ("dsb sy" ::: "memory");
}

int32_t
AcArmSmp::startCpuCore (uint32_t cpuIdx)
{
  if (mBase == nullptr) {
    return -1;
  }

  IOLockLock (mLock);
  writeReg32 (kVsmpRegCpuOn, cpuIdx);
  int32_t  rc     = (int32_t)readReg32 (kVsmpRegLastStatus);
  uint32_t online = readReg32 (kVsmpRegOnline);
  IOLockUnlock (mLock);

  IOLog ("AcArmSmp: enableCPUCore cpu=%u rc=%d online=0x%x\n", cpuIdx, rc, online);
  return rc;
}

bool
AcArmSmp::start (IOService *provider)
{
  if (!IOPMGR::start (provider)) {
    return false;
  }

  mProvider    = provider;
  mLock        = IOLockAlloc ();
  mCallFuncSym = OSSymbol::withCString ("callAppleARMFunction");
  if ((mLock == nullptr) || (mCallFuncSym == nullptr)) {
    return false;
  }

  mMap = provider->mapDeviceMemoryWithIndex (0);
  if (mMap == nullptr) {
    IOLog ("AcArmSmp: failed to map EL2 vSMP doorbell MMIO\n");
    return false;
  }

  mBase = (volatile uint8_t *)mMap->getVirtualAddress ();

  uint32_t info   = readReg32 (kVsmpRegInfo);
  uint32_t magic  = (info >> 8) & 0xFFFFFFu;
  uint32_t cpus   = info & 0xFFu;
  uint32_t online = readReg32 (kVsmpRegOnline);
  if (magic != kVsmpMagic) {
    IOLog ("AcArmSmp: unexpected vSMP magic 0x%08x\n", info);
    return false;
  }

  /* Also publish IOFunctionParent for legacy AppleARMFunction callers if present. */
  OSData *phandleData = OSDynamicCast (OSData, provider->getProperty ("AAPL,phandle"));
  if (phandleData == nullptr) {
    phandleData = OSDynamicCast (OSData, provider->getProperty ("phandle"));
  }
  if ((phandleData != nullptr) && (phandleData->getLength () >= sizeof (uint32_t))) {
    uint32_t phandle = *(const uint32_t *)phandleData->getBytesNoCopy ();
    char     parentKey[32];
    snprintf (parentKey, sizeof (parentKey), "IOFunctionParent%08X", phandle);

    OSData *empty = OSData::withBytesNoCopy (nullptr, 0);
    if (empty != nullptr) {
      setProperty (parentKey, empty);
      empty->release ();
    }
  }

  IOLog ("AcArmSmp: IOPMGR provider online (cpus=%u online=0x%x)\n", cpus, online);

  /*
   * Register for IOAllCPUInitialized (published right after XNU's
   * ml_cpu_init_completed / sched_edge_init) to program heterogeneous E<->P
   * QoS migration and work-stealing edges in the absence of AppleCLPC.
   */
  OSDictionary *cpuInitMatch = IOService::resourceMatching ("IOAllCPUInitialized");
  if (cpuInitMatch != nullptr) {
    mCpuInitNotifier = IOService::addMatchingNotification (gIOPublishNotification, cpuInitMatch,
                                                           &AcArmSmp::cpuInitNotificationHandler, this, nullptr, 0);
    cpuInitMatch->release ();
    if ((mCpuInitNotifier != nullptr) && (__atomic_load_n (&mEdgeConfigured, __ATOMIC_ACQUIRE) != 0u)) {
      mCpuInitNotifier->remove ();
      mCpuInitNotifier = nullptr;
    }
  }

  registerService ();
  return true;
}

bool
AcArmSmp::cpuInitNotificationHandler (void *target, void *refCon, IOService *newService, IONotifier *notifier)
{
  (void)refCon;
  (void)newService;
  (void)notifier;

  AcArmSmp *self = static_cast<AcArmSmp *> (target);
  if (self == nullptr) {
    return false;
  }

  if (__atomic_exchange_n (&self->mEdgeConfigured, 1u, __ATOMIC_ACQ_REL) == 0u) {
    self->configureHeterogeneousEdges ();
    self->applyPerfInitOps ();
  }

  return true;
}

void
AcArmSmp::configureHeterogeneousEdges ()
{
  const uint8_t *topo = static_cast<const uint8_t *> (ml_get_topology_info ());
  if (topo == nullptr) {
    return;
  }

  uint32_t numClusters = *reinterpret_cast<const uint32_t *> (topo + kTopoNumClustersOffset);
  if (numClusters != 2u) {
    IOLog ("AcArmSmp: topology reports %u cluster(s); skipping dual-cluster sched_edge setup\n", numClusters);
    return;
  }

  uint64_t      curEdges[4] = {};
  const uint8_t reqAll[4]   = {1u, 1u, 1u, 1u};
  sched_perfcontrol_edge_matrix_get (curEdges, reqAll, 0u, 2u);

  /*
   * XNU's boot sched_edge_init disables E->P (migratable=0) while leaving
   * P->E enabled (migratable=1, weight=64). Detect cluster indices dynamically
   * from the live matrix rather than assuming pset numbering.
   */
  uint32_t eIdx;
  uint32_t pIdx;
  if (((curEdges[1] & kEdgeMigratable) == 0ULL) && ((curEdges[2] & kEdgeMigratable) != 0ULL)) {
    eIdx = 0u;
    pIdx = 1u;
  } else if (((curEdges[2] & kEdgeMigratable) == 0ULL) && ((curEdges[1] & kEdgeMigratable) != 0ULL)) {
    eIdx = 1u;
    pIdx = 0u;
  } else {
    IOLog ("AcArmSmp: sched_edge already active or homogeneous (0->1=0x%llx 1->0=0x%llx)\n",
           (unsigned long long)curEdges[1], (unsigned long long)curEdges[2]);
    return;
  }

  uint64_t edges[2][2][kEdgeQosSlots]   = {};
  uint8_t  changes[2][2][kEdgeQosSlots] = {};

  /* E -> P: promote active QoS classes to P-cores; keep Background on E-cores. */
  edges[eIdx][pIdx][kSlotSharedRsrc] = makeSchedEdge (0u);
  edges[eIdx][pIdx][kSlotBg]         = kEdgeDisabled;
  edges[eIdx][pIdx][kSlotUt]         = makeSchedEdge (32u);
  edges[eIdx][pIdx][kSlotDf]         = makeSchedEdge (0u);
  edges[eIdx][pIdx][kSlotFg]         = makeSchedEdge (0u);
  edges[eIdx][pIdx][kSlotFixpri]     = makeSchedEdge (0u);
  edges[eIdx][pIdx][kSlotIn]         = makeSchedEdge (0u);

  /* P -> E: keep active work on P-cores until loaded, drain BG/UT down to E-cores. */
  edges[pIdx][eIdx][kSlotSharedRsrc] = makeSchedEdge (64u);
  edges[pIdx][eIdx][kSlotBg]         = makeSchedEdge (0u);
  edges[pIdx][eIdx][kSlotUt]         = makeSchedEdge (0u);
  edges[pIdx][eIdx][kSlotDf]         = makeSchedEdge (64u);
  edges[pIdx][eIdx][kSlotFg]         = makeSchedEdge (64u);
  edges[pIdx][eIdx][kSlotFixpri]     = makeSchedEdge (64u);
  edges[pIdx][eIdx][kSlotIn]         = makeSchedEdge (64u);

  for (uint32_t slot = kSlotSharedRsrc; slot <= kSlotIn; slot++) {
    changes[eIdx][pIdx][slot] = 1u;
    changes[pIdx][eIdx][slot] = 1u;
  }

  sched_perfcontrol_edge_matrix_by_qos_set (&edges[0][0][0], &changes[0][0][0], 0u, 2u);

  uint64_t postEdges[4] = {};
  sched_perfcontrol_edge_matrix_get (postEdges, reqAll, 0u, 2u);
  IOLog ("AcArmSmp: configured heterogeneous E(%u)<->P(%u) sched_edge QoS matrix (E->P=0x%llx P->E=0x%llx)\n", eIdx,
         pIdx, (unsigned long long)postEdges[(eIdx * 2u) + pIdx], (unsigned long long)postEdges[(pIdx * 2u) + eIdx]);
}

void
AcArmSmp::applyPerfInitOps ()
{
  if (mProvider == nullptr) {
    return;
  }

  OSData *opsData = OSDynamicCast (OSData, mProvider->getProperty ("perf-init-ops"));
  if (opsData == nullptr) {
    return;
  }

  uint32_t totalBytes = opsData->getLength ();
  if ((totalBytes < sizeof (PerfInitOp)) || ((totalBytes % sizeof (PerfInitOp)) != 0u)) {
    IOLog ("AcArmSmp: ignoring malformed perf-init-ops property (%u bytes)\n", totalBytes);
    return;
  }

  uint32_t count = totalBytes / (uint32_t)sizeof (PerfInitOp);
  if (count > kMaxPerfInitOps) {
    count = kMaxPerfInitOps;
  }

  const uint8_t *raw = static_cast<const uint8_t *> (opsData->getBytesNoCopy ());
  if (raw == nullptr) {
    return;
  }

  for (uint32_t i = 0u; i < count; i++) {
    PerfInitOp op = {};
    memcpy (&op, raw + (i * sizeof (PerfInitOp)), sizeof (op));
    if ((op.physAddr == 0ULL) || ((op.physAddr & 3ULL) != 0ULL)) {
      IOLog ("AcArmSmp: skip invalid perf-op[%u] pa=0x%llx\n", i, (unsigned long long)op.physAddr);
      continue;
    }

    uint64_t pageBase = op.physAddr & ~kMmioPageMask;
    uint32_t pageOff  = (uint32_t)(op.physAddr & kMmioPageMask);

    IOMemoryDescriptor *md = IOMemoryDescriptor::withPhysicalAddress (
      static_cast<IOPhysicalAddress> (pageBase), static_cast<IOByteCount> (kMmioPageSize), kIODirectionInOut);
    if (md == nullptr) {
      IOLog ("AcArmSmp: perf-op[%u] failed to create descriptor for pa=0x%llx\n", i, (unsigned long long)op.physAddr);
      continue;
    }

    IOMemoryMap *map = md->createMappingInTask (kernel_task, 0, kIOMapAnywhere | kIOMapInhibitCache);
    if (map == nullptr) {
      IOLog ("AcArmSmp: perf-op[%u] failed to map pa=0x%llx\n", i, (unsigned long long)op.physAddr);
      md->release ();
      continue;
    }

    volatile uint32_t *reg = reinterpret_cast<volatile uint32_t *> (map->getVirtualAddress () + pageOff);
    if (op.mask == 0u) {
      /* Mask 0 denotes a diagnostic readback after a brief settling delay. */
      IODelay (100u);
      uint32_t val = *reg;
      __asm__ volatile ("dsb ld" ::: "memory");
      IOLog ("AcArmSmp: perf-op[%u] read pa=0x%llx val=0x%08x\n", i, (unsigned long long)op.physAddr, val);
    } else {
      uint32_t before = *reg;
      __asm__ volatile ("dsb ld" ::: "memory");
      uint32_t after = (op.mask == 0xFFFFFFFFu) ? op.value : ((before & ~op.mask) | (op.value & op.mask));
      __asm__ volatile ("dsb st" ::: "memory");
      *reg = after;
      __asm__ volatile ("dsb sy" ::: "memory");
      uint32_t readback = *reg;
      __asm__ volatile ("dsb ld" ::: "memory");
      IOLog ("AcArmSmp: perf-op[%u] pa=0x%llx 0x%08x -> 0x%08x (readback=0x%08x)\n", i, (unsigned long long)op.physAddr,
             before, after, readback);
    }

    map->release ();
    md->release ();
  }
}

void
AcArmSmp::enableCPUCore (unsigned int cpu_id, unsigned long long entry_pa)
{
  (void)entry_pa;
  (void)startCpuCore (cpu_id);
}

void
AcArmSmp::enableCPUCore (unsigned int cpu_id)
{
  (void)startCpuCore (cpu_id);
}

void
AcArmSmp::disableCPUCore (unsigned int cpu_id)
{
  IOLog ("AcArmSmp: ignore disableCPUCore cpu=%u\n", cpu_id);
}

void
AcArmSmp::enableCPUCluster (unsigned int cluster_id)
{
  (void)cluster_id;
}

void
AcArmSmp::disableCPUCluster (unsigned int cluster_id)
{
  (void)cluster_id;
}

void
AcArmSmp::initCPUIdle (ml_processor_info *processor_info)
{
  (void)processor_info;
}

void
AcArmSmp::enterCPUIdle (unsigned long long *idle_time)
{
  (void)idle_time;
}

void
AcArmSmp::exitCPUIdle (unsigned long long *idle_time)
{
  (void)idle_time;
}

void
AcArmSmp::updateCPUIdle (unsigned long long *idle_time)
{
  (void)idle_time;
}

IOReturn
AcArmSmp::callPlatformFunction (const OSSymbol *functionName, bool waitForFunction, void *param1, void *param2,
                                void *param3, void *param4)
{
  if ((functionName != nullptr) && (functionName == mCallFuncSym)) {
    const OSData *data = OSDynamicCast (OSData, (const OSObject *)param1);
    if ((data == nullptr) || (data->getLength () < (3u * sizeof (uint32_t)))) {
      return kIOReturnBadArgument;
    }

    const uint32_t *cells  = (const uint32_t *)data->getBytesNoCopy ();
    uint32_t        fourcc = cells[1];
    uint32_t        cpuIdx = cells[2];
    uintptr_t       enable = (uintptr_t)param2;

    if (fourcc != kFourccCore) {
      return kIOReturnUnsupported;
    }

    if (enable == 0u) {
      return kIOReturnSuccess;
    }

    int32_t rc = startCpuCore (cpuIdx);
    return ((rc == 0) || (rc == kPsciAlreadyOn)) ? kIOReturnSuccess : kIOReturnError;
  }

  return IOPMGR::callPlatformFunction (functionName, waitForFunction, param1, param2, param3, param4);
}

void
AcArmSmp::stop (IOService *provider)
{
  if (mCpuInitNotifier != nullptr) {
    mCpuInitNotifier->remove ();
    mCpuInitNotifier = nullptr;
  }

  mProvider = nullptr;
  IOPMGR::stop (provider);
}

void
AcArmSmp::free ()
{
  if (mCpuInitNotifier != nullptr) {
    mCpuInitNotifier->remove ();
    mCpuInitNotifier = nullptr;
  }

  mProvider = nullptr;

  if (mMap != nullptr) {
    mMap->release ();
    mMap  = nullptr;
    mBase = nullptr;
  }

  if (mCallFuncSym != nullptr) {
    mCallFuncSym->release ();
    mCallFuncSym = nullptr;
  }

  if (mLock != nullptr) {
    IOLockFree (mLock);
    mLock = nullptr;
  }

  IOPMGR::free ();
}
