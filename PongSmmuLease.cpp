/* Standalone SMMU lease extracted from PongPlatformResources.cpp.
 * On thor, PongPower's other components (USB regulator, audio, ADSP) are
 * unavailable; this file provides only the two functions NativeUfs
 * references for exclusive SMMU context access. */
#include <IOKit/IOLib.h>
#include <libkern/OSAtomic.h>

static IOSimpleLock *thor_smmu_lease_lock_var = nullptr;
static volatile bool thor_smmu_lease_held = false;

extern "C" bool pong_smmu_lease_lock(void) {
    if (!thor_smmu_lease_lock_var) {
        thor_smmu_lease_lock_var = IOSimpleLockAlloc();
        if (!thor_smmu_lease_lock_var) return false;
    }
    IOSimpleLockLock(thor_smmu_lease_lock_var);
    thor_smmu_lease_held = true;
    return true;
}

extern "C" void pong_smmu_lease_unlock(void) {
    thor_smmu_lease_held = false;
    if (thor_smmu_lease_lock_var) {
        IOSimpleLockUnlock(thor_smmu_lease_lock_var);
    }
}
