/*
 * Reclaim idle objects only. Never wait for a driver lock, a fence or a
 * pending clear. VM releases run outside both locks. Included by AnnibaleGPU.cpp.
 */
extern "C" uint64_t annibale_gpu_jetsam_reclaim(void);

uint64_t
AnnibaleGPUUserClient::jetsamReclaimAll(void)
{
	const uint32_t budget = GPU_GARBAGE_CAP / 2;
	uint64_t freed = MiniIOSurfaceDrainKept(true);

	/* Startup can still free gGPULock on any failure before publication. */
	if (__atomic_load_n(&gGPUService, __ATOMIC_ACQUIRE) == NULL || !IOLockTryLock(gGPULock)) {
		return freed;
	}
	struct gpu_garbage garbage = {};

	/* fLeft belongs to normal fence retirement, not a pressure callback.
	 * Limit unmaps across all clients and flush the batch once, unlocked. */
	for (uint32_t i = 0; i < GPU_CLIENTS && garbage.memory_count < budget; i++) {
		AnnibaleGPUUserClient * c = gGPUClients[i];
		if (c == NULL || c->fKept == NULL || c->fKeptBytes == 0) {
			continue;
		}
		if (gGPUReported || !annibale_gpu_accepting() || !annibale_gpu_ready()) {
			break;
		}
		for (uint32_t k = 0; k < GPU_KEPT && garbage.memory_count < budget && c->fKeptBytes; k++) {
			struct gpu_kept * entry = &c->fKept[k];
			if (entry->memory == NULL) {
				continue;
			}
			uint64_t bytes = entry->size;
			if (!c->dropKept(entry, &garbage)) {
				break;
			}
			freed += bytes;
		}
	}
	IOLockUnlock(gGPULock);
	gpuGarbageFlush(&garbage);
	return freed;
}

extern "C" uint64_t
annibale_gpu_jetsam_reclaim(void)
{
	return AnnibaleGPUUserClient::jetsamReclaimAll();
}
