/*
 * Public kernel interface for the shared K90 SPMI v7 PMIC LITE / GPIO9 read-only probe
 * and ADC5 Gen3/Gen4 SDAM immediate-conversion service (bsd/dev/annibale/annibale_spmi_adc5.c).
 *
 * Shared across thermal (pm8550_display_therm 0x149, xo/cpu/lite_die), charging
 * (pmih010x_usb_therm 0x747, pm8550_conn_therm2 0x14b, charger_therm0 0x046,
 * quiet_therm 0x74a, chg_temp 0x710), and display backlight thermal caps.
 */
#ifndef _SYS_ANNIBALE_SPMI_ADC5_H_
#define _SYS_ANNIBALE_SPMI_ADC5_H_

#include <stdbool.h>
#include <stdint.h>
#include "../dev/annibale/annibale_pmic_adc5.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ANN_PM8550_GPIO9_PPID           0x190u  /* mos-ctrl-gpio: read-only status/mode/en probe */
#define ANN_PMIC_GPIO_REG_STATUS1       0x08u
#define ANN_PMIC_GPIO_REG_MODE_CTL      0x40u
#define ANN_PMIC_GPIO_REG_EN_CTL        0x46u

struct annibale_spmi_probe_entry {
	uint16_t ppid;
	uint16_t apid;
	uint8_t  owner;
	bool     found;
	bool     read_ok;
};

struct annibale_pmic_adc5_probe_snapshot {
	bool                             probed;
	uint32_t                         mode;          /* boot-arg pmic_adc5: 0=off, 1=ro-probe, 2=active */
	struct annibale_spmi_probe_entry lite_spmi;
	struct annibale_pmic_lite_state  lite;
	struct annibale_spmi_probe_entry sdam0_spmi;
	uint8_t                          sdam0_id;
	uint8_t                          sdam0_hs;
	uint8_t                          sdam0_status1;
	uint8_t                          sdam0_eoc;
	uint8_t                          sdam0_conv_req;
	struct annibale_spmi_probe_entry sdam1_spmi;
	uint8_t                          sdam1_id;
	uint8_t                          sdam1_hs;
	uint8_t                          sdam1_status1;
	uint8_t                          sdam1_eoc;
	uint8_t                          sdam1_conv_req;
	struct annibale_spmi_probe_entry gpio9_spmi;
	uint8_t                          gpio9_status1;
	uint8_t                          gpio9_mode_ctl;
	uint8_t                          gpio9_en_ctl;
};

#ifdef KERNEL
/* Boot init: default pmic_adc5=0 does zero MMIO; 1 runs read-only probe; 2 enables SDAM0 if owner==0. */
void annibale_spmi_adc5_init(void);

/* Sleepable immediate conversion serialized by adc5_sdam_mtx. Never call from spinlock/IRQ context. */
enum annibale_adc5_err annibale_adc5_read(enum annibale_adc5_chan_id id,
    struct annibale_adc5_reading *out);

/* Lookup channel descriptor by 12-bit virtual channel (sid << 8 | ch), or NULL if unknown. */
const struct annibale_adc5_channel *annibale_adc5_lookup_vchan(uint16_t vchan);

/* Copy cached boot probe snapshot without live MMIO. */
bool annibale_spmi_adc5_probe_snapshot(struct annibale_pmic_adc5_probe_snapshot *out);

/* Read live PMIC TEMP_ALARM_LITE (0x70c) over read-only APPS observer channel (mode >= 1). */
bool annibale_spmi_pmic_lite_read(struct annibale_pmic_lite_state *out);
#endif

#ifdef __cplusplus
}
#endif

#endif /* _SYS_ANNIBALE_SPMI_ADC5_H_ */
