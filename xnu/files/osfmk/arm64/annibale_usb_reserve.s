/*
 * File-backed 16 KiB-aligned reserved sections (544 KiB total) for local user-side
 * injection of Apple's 23G90 USB Device stack (S8 K1).
 *
 * Intentionally uses S_REGULAR (.space ..., 0) rather than S_ZEROFILL so all four
 * sections exist in the Mach-O file payload and can be stamped offline by usb_inject.py
 * without rewriting load commands or shifting segments. Section names avoid XNU's
 * special startup sections (__kalloc_type, __mod_init_func) so early boot never parses
 * uninjected zeros before AnnibaleUsbInit validates the stamp.
 */

	.section __TEXT,__usb_ro,regular
	.p2align 14
	.globl _annibale_usb_ro_start
_annibale_usb_ro_start:
	.space 0x18000, 0
	.globl _annibale_usb_ro_end
_annibale_usb_ro_end:

	.section __TEXT_EXEC,__usb_text,regular,pure_instructions
	.p2align 14
	.globl _annibale_usb_text_start
_annibale_usb_text_start:
	.space 0x58000, 0
	.globl _annibale_usb_text_end
_annibale_usb_text_end:

	.section __DATA_CONST,__usb_const,regular
	.p2align 14
	.globl _annibale_usb_const_start
_annibale_usb_const_start:
	.space 0x10000, 0
	.globl _annibale_usb_const_end
_annibale_usb_const_end:

	.section __DATA,__usb_data,regular
	.p2align 14
	.globl _annibale_usb_data_start
_annibale_usb_data_start:
	.space 0x08000, 0
	.globl _annibale_usb_data_end
_annibale_usb_data_end:
