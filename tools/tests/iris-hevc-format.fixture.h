/* HEVC colour, depth and stream-change cases for the host decoder harness. */
static void test_hevc_format(VTDecoderSessionRef session) {
	/* Parameter sets and the first access unit of generated 160 x 96 black
	 * HEVC Main and Main 10 clips, encoded with no user-data SEI. */
	static const uint8_t main_config[] =
	    "\x01\x01\x60\x00\x00\x00\x90\x00\x00\x00\x00\x00\x1e\xf0\x00\xfc"
	    "\xfd\xf8\xf8\x00\x00\x0f\x03\xa0\x00\x01\x00\x18\x40\x01\x0c\x01"
	    "\xff\xff\x01\x60\x00\x00\x03\x00\x90\x00\x00\x03\x00\x00\x03\x00"
	    "\x1e\x95\x98\x09\xa1\x00\x01\x00\x29\x42\x01\x01\x01\x60\x00\x00"
	    "\x03\x00\x90\x00\x00\x03\x00\x00\x03\x00\x1e\xa0\x14\x20\x61\x65"
	    "\x95\x9a\x49\x32\xbc\x05\xa0\x20\x00\x00\x03\x00\x20\x00\x00\x03"
	    "\x00\x21\xa2\x00\x01\x00\x07\x44\x01\xc1\x72\xb4\x62\x40";
	static const uint8_t ten_config[] =
	    "\x01\x02\x20\x00\x00\x00\x90\x00\x00\x00\x00\x00\x1e\xf0\x00\xfc"
	    "\xfd\xfa\xfa\x00\x00\x0f\x03\xa0\x00\x01\x00\x18\x40\x01\x0c\x01"
	    "\xff\xff\x02\x20\x00\x00\x03\x00\x90\x00\x00\x03\x00\x00\x03\x00"
	    "\x1e\x95\x98\x09\xa1\x00\x01\x00\x2a\x42\x01\x01\x02\x20\x00\x00"
	    "\x03\x00\x90\x00\x00\x03\x00\x00\x03\x00\x1e\xa0\x14\x20\x61\x36"
	    "\x59\x59\xa4\x93\x2b\xc0\x5a\x02\x00\x00\x03\x00\x02\x00\x00\x03"
	    "\x00\x02\x10\xa2\x00\x01\x00\x07\x44\x01\xc1\x72\xb4\x62\x40";
	static const uint8_t twelve_config[] =
	    "\x01\x02\x20\x00\x00\x00\x90\x00\x00\x00\x00\x00\x1e\xf0\x00\xfc"
	    "\xfd\xfc\xfc\x00\x00\x0f\x03\xa0\x00\x01\x00\x18\x40\x01\x0c\x01"
	    "\xff\xff\x02\x20\x00\x00\x03\x00\x90\x00\x00\x03\x00\x00\x03\x00"
	    "\x1e\x95\x98\x09\xa1\x00\x01\x00\x2a\x42\x01\x01\x02\x20\x00\x00"
	    "\x03\x00\x90\x00\x00\x03\x00\x00\x03\x00\x1e\xa0\x14\x20\x61\x36"
	    "\x59\x59\xa4\x93\x2b\xc0\x5a\x02\x00\x00\x03\x00\x02\x00\x00\x03"
	    "\x00\x02\x10\xa2\x00\x01\x00\x07\x44\x01\xc1\x72\xb4\x62\x40";
	static const uint8_t main_frame[] =
	    "\x00\x00\x00\x1a\x28\x01\xaf\x13\x44\xe8\xe6\x68\xe3\xff\xfd\x17"
	    "\xcf\xc7\xf6\x40\x2d\x58\x98\xf3\x48\xa6\x3b\x29\x40\xe0";
	static const uint8_t in_band_frame[] =
	    "\x00\x00\x00\x18\x40\x01\x0c\x01\xff\xff\x02\x20\x00\x00\x03\x00"
	    "\x90\x00\x00\x03\x00\x00\x03\x00\x1e\x95\x98\x09\x00\x00\x00\x2a"
	    "\x42\x01\x01\x02\x20\x00\x00\x03\x00\x90\x00\x00\x03\x00\x00\x03"
	    "\x00\x1e\xa0\x14\x20\x61\x36\x59\x59\xa4\x93\x2b\xc0\x5a\x02\x00"
	    "\x00\x03\x00\x02\x00\x00\x03\x00\x02\x10\x00\x00\x00\x07\x44\x01"
	    "\xc1\x72\xb4\x62\x40\x00\x00\x00\x1a\x28\x01\xaf\x13\x44\xe8\xe6"
	    "\x68\xe3\xff\xfd\x17\xcf\xc7\xf6\x40\x2d\x58\x98\xf3\x48\xa6\x3b"
	    "\x29\x40\xe0";
	for (unsigned i = 0; i < 2; i++) {
		CMVideoCodecType codec = i ? (CMVideoCodecType)'hev1' : kCMVideoCodecType_HEVC;
		CFTypeRef decoder = NULL;
		assert(vt_create_cb(codec, NULL, &decoder) == noErr);
		const struct iris_cm_vtable *vt = last_created_vtable;
		struct fake_fmt eight = { .base = {1, 1, {0}}, .sub = codec, .w = 160, .h = 96, .cfg = { main_config, sizeof(main_config) - 1 } };
		struct fake_fmt ten = { .full = true, .base = {1, 1, {0}}, .sub = codec, .w = 160, .h = 96, .cfg = { ten_config, sizeof(ten_config) - 1 } };
		struct fake_fmt twelve = { .base = {1, 1, {0}}, .sub = codec, .w = 160, .h = 96, .cfg = { twelve_config, sizeof(twelve_config) - 1 } };
		unsigned opened = sim_opened_sessions;
		assert(vt->derived_class->start_session(decoder, session, &twelve) == kVTVideoDecoderUnsupportedDataFormatErr);
		assert(sim_opened_sessions == opened);
		assert(vt->derived_class->start_session(decoder, session, &ten) == noErr);
		assert(sim_opened_sessions == opened + 1);
		/* The SPS says limited even though the container requests full. */
		assert(output_format == kCVPixelFormatType_420YpCbCr10BiPlanarVideoRange);
		assert(vt->derived_class->can_accept_format(decoder, &ten));
		/* Flip only video_full_range_flag (SPS RBSP bit 215, with three
		 * emulation prevention bytes before it). Test the opposite mismatch. */
		uint8_t full_config[sizeof(ten_config) - 1];
		memcpy(full_config, ten_config, sizeof(full_config));
		const size_t range_byte = 57 + 215 / 8 + 3;
		assert(full_config[range_byte] == 0x5a);
		full_config[range_byte] |= 1;
		struct fake_fmt full = { .base = {1, 1, {0}}, .sub = codec, .w = 160, .h = 96,
		    .cfg = { full_config, sizeof(full_config) } };
		assert(!vt->derived_class->can_accept_format(decoder, &full));
		assert(vt->derived_class->reset_format(decoder, session, &full) == noErr);
		assert(output_format == kCVPixelFormatType_420YpCbCr10BiPlanarFullRange);
		assert(vt->derived_class->can_accept_format(decoder, &full));
		assert(!vt->derived_class->can_accept_format(decoder, &ten));
		assert(!vt->derived_class->can_accept_format(decoder, &eight));
		eight.primaries = "ITU_R_709_2";
		eight.matrix = "ITU_R_601_4";
		eight.transfer = "ITU_R_709_2";
		assert(vt->derived_class->start_session(decoder, session, &eight) == noErr);
		assert(vt->derived_class->can_accept_format(decoder, &eight));
		test_format_change(vt, decoder, &eight, session);
		assert(output_format == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange);
		expected_format = &eight;
		assert(!vt->derived_class->can_accept_format(decoder, &ten));
		assert(vt->derived_class->reset_format(decoder, session, &twelve) == kVTVideoDecoderUnsupportedDataFormatErr);
		assert(sim_opened_sessions == opened + 3);
		int outputs = emit_calls;
		struct fake_sample frame = { main_frame, sizeof(main_frame) - 1, false };
		assert(vt->derived_class->decode_frame(decoder, (VTDecodeFrameRef)(uintptr_t)1, &frame, 0, NULL) == noErr);
		assert(emit_calls == outputs + 1 && emitted_images[outputs]);
		struct fake_fmt in_band = { .base = {1, 1, {0}}, .sub = codec, .w = 160, .h = 96 };
		if (codec == (CMVideoCodecType)'hev1') {
			/* The elementary sample carries its VPS, SPS and PPS before the IDR. */
			expected_format = &in_band;
			assert(vt->derived_class->start_session(decoder, session, &in_band) == noErr);
			frame = (struct fake_sample){ in_band_frame, sizeof(in_band_frame) - 1, false };
		}
		sim_unsupported_format = true;
		assert(vt->derived_class->decode_frame(decoder, (VTDecodeFrameRef)(uintptr_t)2, &frame, 0, NULL) == kVTVideoDecoderUnsupportedDataFormatErr);
		sim_unsupported_format = false;
		assert(emit_calls == outputs + 2 && emitted_statuses[outputs + 1] == kVTVideoDecoderUnsupportedDataFormatErr);
		attr_status = paramErr;
		assert(vt->derived_class->reset_format(decoder, session, &ten) == paramErr);
		assert(!format_refs && !vt->derived_class->can_accept_format(decoder, &ten));
		attr_status = noErr;
		assert(!emitted_images[outputs + 1] && emitted_flags[outputs + 1] == kVTDecodeInfo_FrameDropped);
		assert(vt->base_class->invalidate(decoder) == noErr);
		assert(format_refs == 0 && !vt->derived_class->can_accept_format(decoder, &eight));
		vt->base_class->finalize(decoder);
		CFRelease(decoder);
	}
	assert(cf_live_objects == 0);
	puts("PASS: hvc1 and hev1 agree on 8-bit playback, Main 10 negotiation, reset and in-band format rejection");
}
