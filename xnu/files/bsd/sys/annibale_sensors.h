#ifndef _SYS_ANNIBALE_SENSORS_H_
#define _SYS_ANNIBALE_SENSORS_H_

#include <sys/ioccom.h>
#include <sys/types.h>
#include <stdint.h>

#define ANNIBALE_SENSORS_DEVICE          "/dev/annibale-sensors"

/* Apple Vendor HID usage page (0xFF00) usages for ALS and Proximity */
#define HID_PAGE_APPLE_VENDOR           0xff00
#define HID_USAGE_APPLE_ALS             0x0004
#define HID_USAGE_APPLE_PROXIMITY       0x0008

/* Sensor sample source flags. Publication contract with input26-service: the ALS HID service
 * is registered, and the auto-brightness control loop with it fed, only while at least one of
 * HW_I2C, ADSP_SSC or INJECTED is set; the compile-time placeholder carries DEFAULT alone and
 * never reaches the system. INJECTED is asserted only by writes that carry ALS data (the als_lux
 * boot-arg, the kern.annibale.als_lux sysctl, lux or plain-number writes and whole-sample writes
 * to /dev/annibale-sensors); proximity-only writes must not assert it, or the placeholder
 * als_lux would become publishable. */
#define ANNIBALE_SENSOR_SRC_DEFAULT      (1u << 0)
#define ANNIBALE_SENSOR_SRC_HW_I2C       (1u << 1)
#define ANNIBALE_SENSOR_SRC_ADSP_SSC     (1u << 2)
#define ANNIBALE_SENSOR_SRC_INJECTED     (1u << 3)
#define ANNIBALE_SENSOR_SRC_FRONT_OK     (1u << 4)
#define ANNIBALE_SENSOR_SRC_BACK_OK      (1u << 5)

/* K90 (annibale, SM8750) factory calibration defaults from persist/sensors */
#define ANNIBALE_GLS6151_I2C_ADDR       0x31
#define ANNIBALE_GLS6151_IRQ_GPIO       163
#define ANNIBALE_GLS6151_PROX_OFFSET    585
#define ANNIBALE_GLS6151_PROX_NEAR      1041
#define ANNIBALE_GLS6151_PROX_FAR       747

#define ANNIBALE_STK6A2X_I2C_ADDR       0x47
#define ANNIBALE_STK6A2X_IRQ_GPIO       35

struct annibale_sensor_sample {
	uint64_t timestamp;             /* mach_absolute_time() of latest update */
	uint32_t als_lux;               /* calibrated ambient light illuminance in lux */
	uint32_t clear_raw;             /* front ALS clear channel raw count */
	uint32_t ir_raw;                /* front ALS IR channel raw count */
	uint32_t prox_raw;              /* proximity raw ADC count (crosstalk baseline = 585) */
	uint16_t prox_distance_mm;      /* estimated distance in mm (0 = near, 50 = far) */
	uint8_t  prox_near;             /* 1 = near (detected), 0 = far */
	uint8_t  source_flags;          /* ANNIBALE_SENSOR_SRC_* bitmask */
};

struct annibale_sensors_state {
	struct annibale_sensor_sample sample;
	uint32_t back_als_lux;          /* rear ALS (stk6a2x) illuminance in lux */
	uint32_t prox_crosstalk;        /* proximity crosstalk baseline offset (default 585) */
	uint32_t prox_near_thresh;      /* proximity near threshold (default 1041) */
	uint32_t prox_far_thresh;       /* proximity far threshold (default 747) */
	uint32_t als_scale_milli;       /* ALS calibration multiplier in milli-units (1000 = 1.0x) */
	uint32_t front_irq_gpio;        /* TLMM GPIO 163 pin state */
	uint32_t back_irq_gpio;         /* TLMM GPIO 35 pin state */
	uint32_t poll_count;            /* cumulative sensor poll/update count */
};

#define ANNIBALE_SENSORS_GET_STATE       _IOR('S', 1, struct annibale_sensors_state)
#define ANNIBALE_SENSORS_SET_STATE       _IOW('S', 2, struct annibale_sensor_sample)
#define ANNIBALE_SENSORS_CALIBRATE       _IOWR('S', 3, struct annibale_sensors_state)

/* Opt-in diagnostic; EAGAIN until a fresh SSC sample is available. */
struct annibale_accel_snapshot_v1 {
	uint64_t received_at;           /* AP mach_absolute_time(), not the SSC sample clock */
	uint64_t ssc_status;            /* raw SSC status; missing protobuf field decodes as 0 */
	uint32_t sequence;              /* accepted finite SSC samples since boot, modulo 2^32 */
	int32_t sensor_xyz_milli[3];    /* SSC axes: mm/s² for acceleration, mrad/s for angular velocity */
};
#define ANNIBALE_SENSORS_GET_ACCEL_V1    _IOR('S', 4, struct annibale_accel_snapshot_v1)

typedef struct annibale_accel_snapshot_v1 annibale_motion_snapshot_v1;
#define ANNIBALE_SENSORS_GET_GYRO_V1     _IOR('S', 5, annibale_motion_snapshot_v1)
#define ANNIBALE_SENSORS_GET_MAG_V1      _IOR('S', 7, annibale_motion_snapshot_v1)

/* Per-channel AP receive times are zero until that channel has a valid sample. */
struct annibale_environment_snapshot_v1 {
	struct annibale_sensor_sample sample;
	uint64_t als_received_at;
	uint64_t prox_received_at;
};
#define ANNIBALE_SENSORS_GET_ENVIRONMENT_V1 _IOR('S', 6, struct annibale_environment_snapshot_v1)

struct annibale_environment_edge_v1 {
	uint64_t received_at;
	uint32_t sequence;
	uint32_t near;
};

/* Raw channels only: front.als_received_at independently validates lux. */
#define ANNIBALE_ENV_VALID_FRONT_ALS   (1u << 0)
#define ANNIBALE_ENV_VALID_FRONT_IR    (1u << 1)
#define ANNIBALE_ENV_VALID_BACK_RAW    (1u << 2)
#define ANNIBALE_ENV_VALID_FRONT_CCT   (1u << 3)

/* Physical CCT bounds accepted by /dev/annibale-sensors (Kelvin). */
#define ANNIBALE_ALS_CCT_MIN_K         1000u
#define ANNIBALE_ALS_CCT_MAX_K         30000u

struct annibale_environment_snapshot_v2 {
	struct annibale_environment_snapshot_v1 front;
	uint64_t generation;
	uint64_t back_received_at;
	uint32_t back_als_lux;
	uint32_t back_raw;
	uint32_t valid;
	uint32_t edge_count;
	struct annibale_environment_edge_v1 edges[4];
};
#define ANNIBALE_SENSORS_GET_ENVIRONMENT_V2 _IOR('S', 9, struct annibale_environment_snapshot_v2)

/* Fixed 168-byte little-endian arm64 ABI extending v2 with front CCT (GLS6151 cct_front). */
struct annibale_environment_snapshot_v3 {
	struct annibale_environment_snapshot_v2 v2; /* offset   0, size 144 */
	uint64_t cct_received_at;                   /* offset 144: mach_absolute_time(), 0 until valid */
	uint32_t cct_kelvin;                        /* offset 152: calibrated front CCT in Kelvin */
	uint32_t cct_status;                        /* offset 156: raw SSC status (0 if injected) */
	uint32_t cct_flags;                         /* offset 160: ANNIBALE_SENSOR_SRC_* for CCT */
	uint32_t reserved;                          /* offset 164: zero */
};
#define ANNIBALE_SENSORS_GET_ENVIRONMENT_V3 _IOR('S', 15, struct annibale_environment_snapshot_v3)

/* Each timestamp belongs to this sample. The SSC clock has not been aligned to Mach time. */
struct annibale_motion_snapshot_v2 {
	annibale_motion_snapshot_v1 sample;
	uint64_t ssc_ticks;
	uint64_t flags;
};
#define ANNIBALE_MOTION_HAS_SSC_TICKS  (1ULL << 0)
#define ANNIBALE_SENSORS_GET_ACCEL_V2  _IOR('S', 4, struct annibale_motion_snapshot_v2)
#define ANNIBALE_SENSORS_GET_GYRO_V2   _IOR('S', 5, struct annibale_motion_snapshot_v2)
#define ANNIBALE_SENSORS_GET_MAG_V2    _IOR('S', 8, struct annibale_motion_snapshot_v2)

/* The userland HID event system gives each virtual service a registry ID.
 * CLSPUHIDDriverInterface resolves that ID through IORegistryEntryIDMatching. */
#define ANNIBALE_SENSORS_SET_SPU_ID    _IOW('S', 10, uint64_t)

/* Serialized IOHIDEvent for the FastPath user client of a virtual SPU service. */
struct annibale_spu_event {
	uint64_t registry_id;
	uint32_t length;
	uint8_t data[256];
};
#define ANNIBALE_SENSORS_SPU_EVENT     _IOW('S', 11, struct annibale_spu_event)

/* Sleeps until a sensor has reported since the count that is passed in, and answers the count now. */
#define ANNIBALE_SENSORS_WAIT          _IOWR('S', 12, uint32_t)

/* iOS's DetectionMode of the proximity sensor. With 0 nobody wants to know, and the sensor rests. */
#define ANNIBALE_SENSORS_PROX_MODE     _IOW('S', 13, uint32_t)

/* Read-only TSENS thermal snapshot shared by annibale_cpufreq and input26 (Tarc HID).
 * Fixed 88-byte little-endian arm64 ABI; ioctl reads never touch MMIO or mutate cache. */
#define ANNIBALE_THERMAL_SNAPSHOT_VERSION 1u
#define ANNIBALE_THERMAL_GROUP_CPU0       0u
#define ANNIBALE_THERMAL_GROUP_CPU1       1u
#define ANNIBALE_THERMAL_GROUP_GPU        2u
#define ANNIBALE_THERMAL_GROUPS           3u

struct annibale_thermal_snapshot_v1 {
	uint32_t version;               /* offset  0: ANNIBALE_THERMAL_SNAPSHOT_VERSION (1) */
	uint32_t size;                  /* offset  4: sizeof(struct annibale_thermal_snapshot_v1) (88) */
	uint64_t sequence;              /* offset  8: monotonic publication counter (reads do not increment) */
	uint64_t captured_at;           /* offset 16: mach_absolute_time() when governor scan finished */
	uint64_t peak_at[3];            /* offset 24: mach_absolute_time() of winning sample per group (0 if invalid) */
	int32_t  peak_deci_c[3];        /* offset 48: peak temperature in 0.1 C per group */
	uint32_t valid_groups;          /* offset 60: bit 0=CPU0, bit 1=CPU1, bit 2=GPU; upper bits zero */
	uint32_t raw_mask[3];           /* offset 64: hardware VALID sensors on this scan (bit = sensor channel) */
	uint32_t cached_mask[3];        /* offset 76: <=200 ms cached sensors not raw on this scan (disjoint) */
};
#define ANNIBALE_SENSORS_GET_THERMAL_V1 _IOR('S', 14, struct annibale_thermal_snapshot_v1)

/* Read-only UFS storage case temperature (JEDEC bCaseRoughTemp 0x18) for TN0n HID.
 * Fixed 32-byte little-endian arm64 ABI; returns ENODATA/EAGAIN when unavailable. */
#define ANNIBALE_STORAGE_THERMAL_VERSION 1u
#define ANNIBALE_STORAGE_THERMAL_VALID   (1u << 0)
#define ANNIBALE_STORAGE_THERMAL_CACHED  (1u << 1)

struct annibale_storage_thermal_v1 {
	uint32_t version;               /* offset  0: ANNIBALE_STORAGE_THERMAL_VERSION (1) */
	uint32_t size;                  /* offset  4: sizeof(struct annibale_storage_thermal_v1) (32) */
	uint64_t captured_at;           /* offset  8: mach_absolute_time() of UFS query */
	int32_t  temp_deci_c;           /* offset 16: UFS bCaseRoughTemp in 0.1 C */
	uint32_t raw_attr;              /* offset 20: raw UFS attribute 0x18 (0 = unsupported) */
	uint32_t flags;                 /* offset 24: ANNIBALE_STORAGE_THERMAL_* */
	uint32_t reserved;              /* offset 28: zero */
};
#define ANNIBALE_SENSORS_GET_STORAGE_THERMAL_V1 _IOR('S', 16, struct annibale_storage_thermal_v1)

/* Read-only ADSP SSC pedometer snapshot for 0xff0c/1 locationd StepCountUpdate.
 * Fixed 48-byte little-endian arm64 ABI; returns EAGAIN until SSC pedometer has reported. */
#define ANNIBALE_PEDOMETER_SNAPSHOT_VERSION   1u
#define ANNIBALE_PEDOMETER_FLAG_HAS_SSC_TICKS (1u << 0)
#define ANNIBALE_PEDOMETER_FLAG_CONFIG_ONLY   (1u << 1)
#define ANNIBALE_PEDOMETER_FLAG_REBASED       (1u << 2)

struct annibale_pedometer_snapshot_v1 {
	uint32_t version;               /* offset  0: ANNIBALE_PEDOMETER_SNAPSHOT_VERSION (1) */
	uint32_t size;                  /* offset  4: sizeof(struct annibale_pedometer_snapshot_v1) (48) */
	uint32_t sequence;              /* offset  8: accepted pedometer event count since boot */
	uint32_t flags;                 /* offset 12: ANNIBALE_PEDOMETER_FLAG_* */
	uint64_t received_at;           /* offset 16: mach_absolute_time() of latest accepted event */
	uint64_t ssc_ticks;             /* offset 24: ADSP SSC timestamp ticks (valid iff HAS_SSC_TICKS) */
	uint64_t generation;            /* offset 32: monotonic session/rebase counter */
	uint32_t step_count;            /* offset 40: monotonic cumulative steps since boot */
	uint32_t raw_step_count;        /* offset 44: latest raw ADSP step_count */
};
#define ANNIBALE_SENSORS_GET_PEDOMETER_V1 _IOR('S', 17, struct annibale_pedometer_snapshot_v1)

#ifdef KERNEL
#ifdef __cplusplus
extern "C" {
#endif
void annibale_sensors_init(void);
void annibale_sensors_report(uint32_t als_lux, uint32_t clear_raw, uint32_t ir_raw,
    uint32_t prox_raw, uint8_t prox_near, uint8_t source_flags);
int annibale_sensors_accel_xyz(int32_t xyz[3], uint64_t * received_at);
int annibale_sensors_mag_xyz(int32_t xyz[3], uint64_t * received_at);
int annibale_spu_post_event(uint64_t registry_id, const void *data, uint32_t length);
int annibale_cpufreq_thermal_snapshot(struct annibale_thermal_snapshot_v1 *out);
#ifdef __cplusplus
}
#endif
#endif

#endif /* _SYS_ANNIBALE_SENSORS_H_ */
