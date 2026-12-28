/* SwapSetLayer writes a delta. The 23G90 display server can advance its UI
 * without supplying a new video surface. Keep the submitted geometry and a
 * reference to each live plane on the submitting connection. Never keep pixels.
 *
 * Commit under fSwapLock only after a queue position has been reserved. Each
 * queued frame owns its own references, so later updates and client teardown
 * cannot invalidate a frame still waiting for the presenter. */
struct MiniFramebufferLayers {
	struct Plane {
		MiniIOSurface *surface;
		uint32_t sid, enabled;
		int32_t src[4], dst[4];
	};
	Plane plane[SWAP_LAYERS];

	void reset()
	{
		for (auto &p : plane) {
			if (p.surface) MiniIOSurfaceDrop(p.surface);
			p = {};
		}
	}

	void snapshot(const uint8_t *request, uint8_t *queued, MiniIOSurface **surfaces)
	{
		memcpy(queued, request, SWAP_SIZE);
		uint32_t set = swapWord(request, SWAP_LAYERS_SET);
		uint32_t completed = swapWord(request, SWAP_LAYERS_CLEARED);
		for (unsigned i = 0; i < SWAP_LAYERS; ++i) {
			Plane &p = plane[i];
			uint32_t bit = 1u << i;
			if (set & bit) {
				uint32_t sid = swapWord(request, SWAP_SURFACE(i));
				/* A null setter after a non-null setter can leave the first ID
				 * in the request, with both rectangles zeroed. */
				if ((completed & bit) && !swapWord(request, SWAP_SOURCE(i) + 8) &&
				    !swapWord(request, SWAP_DEST(i) + 8)) sid = 0;
				MiniIOSurface *next = sid ? MiniIOSurfaceCopy(sid) : NULL;
				if (p.surface) MiniIOSurfaceDrop(p.surface);
				p = {};
				if (next) {
					p.surface = next;
					p.sid = sid;
					p.enabled = swapWord(request, SWAP_ENABLED(i));
					memcpy(p.src, request + SWAP_SOURCE(i), sizeof(p.src));
					memcpy(p.dst, request + SWAP_DEST(i), sizeof(p.dst));
				} else if (sid) {
					/* Report this failed lookup only on the request that made it. */
					surfaces[i] = NULL;
					continue;
				}
			}
			/* A fence-only transaction has nothing to draw. Its masks and
			 * the layer state for the next real update remain unchanged. */
			const Plane empty = {};
			const Plane &out = set ? p : empty;
			memcpy(queued + SWAP_SURFACE(i), &out.sid, sizeof(out.sid));
			memcpy(queued + SWAP_ENABLED(i), &out.enabled, sizeof(out.enabled));
			memcpy(queued + SWAP_SOURCE(i), out.src, sizeof(out.src));
			memcpy(queued + SWAP_DEST(i), out.dst, sizeof(out.dst));
			/* A held surface pins its SID in gSurfaceTable. */
			surfaces[i] = out.surface ? MiniIOSurfaceCopy(out.sid) : NULL;
		}
	}
};
