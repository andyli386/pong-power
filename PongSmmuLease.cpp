/* Standalone SMMU lease extracted from PongPlatformResources.cpp.
 * On thor, PongPower's other components (USB regulator, audio, ADSP) are
 * unavailable; this file provides only the two functions NativeUfs
 * references for exclusive SMMU context access.
 *
 * THOR fix: the lease must use IOLock (sleepable, preemption stays enabled)
 * exactly like PongPlatformResources.cpp. The first extraction used an
 * IOSimpleLock held across the whole lease region; IOSimpleLock disables
 * preemption while held, so mapPhys() inside the region took an
 * IORecursiveLock with preemption disabled and panicked every boot
 * (lck_mtx_lock_is_sleepable_panic, caller mapPhys+0x38 in hostBringUp). */
#include <IOKit/IOLib.h>

static IOLock *thor_smmu_lease_lock_var = nullptr;

extern "C" bool pong_smmu_lease_lock(void) {
    if (!thor_smmu_lease_lock_var) {
        thor_smmu_lease_lock_var = IOLockAlloc();
        if (!thor_smmu_lease_lock_var) return false;
    }
    IOLockLock(thor_smmu_lease_lock_var);
    return true;
}

extern "C" void pong_smmu_lease_unlock(void) {
    if (thor_smmu_lease_lock_var) {
        IOLockUnlock(thor_smmu_lease_lock_var);
    }
}
