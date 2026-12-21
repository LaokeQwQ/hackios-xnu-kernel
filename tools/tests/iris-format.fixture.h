/* Local stand-ins for the Apple media types. Included before and after the decoder. */
#ifndef IRIS_FORMAT_CHECKS
enum {
	kCVPixelFormatType_420YpCbCr8BiPlanarFullRange = 0x34323066u,
	kCVPixelFormatType_420YpCbCr10BiPlanarFullRange = 0x78663230u,
	kCVAttachmentMode_ShouldPropagate = 1,
};
#define kCMFormatDescriptionExtension_FullRangeVideo "FullRangeVideo"
#define kCMFormatDescriptionExtension_ColorPrimaries "ColorPrimaries"
#define kCMFormatDescriptionExtension_TransferFunction "TransferFunction"
#define kCMFormatDescriptionExtension_YCbCrMatrix "YCbCrMatrix"
#define kCVImageBufferColorPrimariesKey "CVPrimaries"
#define kCVImageBufferTransferFunctionKey "CVTransfer"
#define kCVImageBufferYCbCrMatrixKey "CVMatrix"

static CFTypeRef CMFormatDescriptionGetExtension(CMFormatDescriptionRef f, CFStringRef k) {
	const struct fake_fmt *fmt = f;
	if (CFEqual(k, kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms)) return f;
	if (CFEqual(k, kCMFormatDescriptionExtension_FullRangeVideo)) return fmt->full ? kCFBooleanTrue : NULL;
	if (CFEqual(k, kCMFormatDescriptionExtension_ColorPrimaries)) return fmt->primaries;
	if (CFEqual(k, kCMFormatDescriptionExtension_TransferFunction)) return fmt->transfer;
	assert(CFEqual(k, kCMFormatDescriptionExtension_YCbCrMatrix));
	return fmt->matrix;
}
static CFTypeID CFStringGetTypeID(void) { return 1; }
static CFTypeID CFGetTypeID(CFTypeRef value) {
	assert(value);
	return value == kCFBooleanTrue || value == &k_false_obj ? 2 : 1;
}
static Boolean CMFormatDescriptionEqual(CMFormatDescriptionRef lhs, CMFormatDescriptionRef rhs) {
	const struct fake_fmt *a = lhs, *b = rhs;
	assert(a && b && a->base.refcnt > 1);
	return a->sub == b->sub && a->w == b->w && a->h == b->h && a->full == b->full &&
	    a->cfg.len == b->cfg.len && (!a->cfg.len || !memcmp(a->cfg.bytes, b->cfg.bytes, a->cfg.len)) &&
	    (a->primaries == b->primaries || CFEqual(a->primaries, b->primaries)) &&
	    (a->transfer == b->transfer || CFEqual(a->transfer, b->transfer)) &&
	    (a->matrix == b->matrix || CFEqual(a->matrix, b->matrix));
}
static unsigned color_index(CFStringRef key) {
	if (CFEqual(key, kCVImageBufferColorPrimariesKey)) return 0;
	if (CFEqual(key, kCVImageBufferTransferFunctionKey)) return 1;
	assert(CFEqual(key, kCVImageBufferYCbCrMatrixKey));
	return 2;
}
static void CVBufferSetAttachment(CVPixelBufferRef p, CFStringRef k, CFTypeRef v, unsigned mode) {
	assert(mode == kCVAttachmentMode_ShouldPropagate && v);
	((struct fake_pixbuf *)p)->tags[color_index(k)] = v;
}
static void CVBufferRemoveAttachment(CVPixelBufferRef p, CFStringRef k) {
	((struct fake_pixbuf *)p)->tags[color_index(k)] = NULL;
}
static void verify_color_tags(CVImageBufferRef img) {
	const struct fake_pixbuf *p = img;
	assert(expected_format && expected_format->base.refcnt == 2 && format_refs == 1);
	assert(p->tags[0] == expected_format->primaries);
	assert(p->tags[1] == expected_format->transfer);
	assert(p->tags[2] == expected_format->matrix);
}
#else
static void test_format_change(const struct iris_cm_vtable *vt, CFTypeRef decoder,
    struct fake_fmt *format, VTDecoderSessionRef session) {
	const struct iris_vt_decoder_class *ops = vt->derived_class;
	struct fake_fmt next = *format;
	next.base.refcnt = 1;
	assert(ops->can_accept_format(decoder, &next));
	next.full = !format->full;
	assert(!ops->can_accept_format(decoder, &next));
	next.full = format->full;
	next.primaries = "ITU_R_2020";
	assert(!ops->can_accept_format(decoder, &next));
	next.primaries = format->primaries;
	next.matrix = "ITU_R_2020";
	assert(!ops->can_accept_format(decoder, &next));
	next.matrix = format->matrix;
	next.transfer = "SMPTE_ST_2084_PQ";
	assert(!ops->can_accept_format(decoder, &next));
	next.transfer = format->transfer;
	uint8_t changed[512];
	assert(next.cfg.len > 7 && next.cfg.len <= sizeof(changed));
	memcpy(changed, next.cfg.bytes, next.cfg.len);
	changed[next.cfg.len - 1] ^= 1;
	next.cfg.bytes = changed;
	assert(!ops->can_accept_format(decoder, &next));
	/* A failed reset must leave both the original colour and the NAL framing intact. */
	next.cfg.len = 6;
	assert(ops->reset_format(decoder, session, &next) == kVTVideoDecoderBadDataErr);
	assert(ops->can_accept_format(decoder, format));
	assert(format_refs == 1 && format->base.refcnt == 2 && next.base.refcnt == 1);
}
#endif
