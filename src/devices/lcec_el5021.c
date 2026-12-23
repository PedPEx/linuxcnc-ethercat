// SPDX-License-Identifier: GPL-2.0-or-later
//
/// @file
/// @brief Driver for Beckhoff EL5021 / EL5021-0090 SinCos encoder terminal
///
/// Pins and modParams use the same names, types and directions as in
/// lcec_ep5101.c ("EP5101") and lcec_el5101_32.c ("EL5101-32"), so the three
/// devices are interchangeable by changing type= in ethercat-conf.xml. The
/// index handling is identical, so the separate bec_enc_homing HAL component
/// is no longer needed.
///
/// PDO layout (fixed: Enable PDO Assign: no, Enable PDO Configuration: no;
/// verified on hardware via dmesg, 0x1A01 does not exist on this revision)
///   0x1A00  bit   0      6000:01 Latch C valid
///           bit   2      6000:03 Set counter done
///           bit   3      6001:04 Frequency error
///           bit   4      6001:05 Amplitude error
///           bit  10      6000:0B Status of input C
///           bit  13      6000:0E Sync error
///           bit  14      6000:0F TxPDO State
///           bit  15      6000:10 TxPDO Toggle
///           bits 16..47  6000:11 Counter value (32 bit)
///           bits 48..79  6000:12 Latch value   (32 bit)
///   0x1600  bit   0      7000:01 Enable latch C
///           bit   2      7000:03 Set counter
///           bits 16..47  7000:11 Set counter value (32 bit)
///
/// Startup SDOs
///   8000:01 enableCReset, 8000:0E reversionOfRotation,
///   8001:01 enableFrequencyError, 8001:02 enableAmplitudeError,
///   8001:11 analogResolution
///   All of them are written on EVERY start, independent of the configured
///   value. The terminal retains CoE values (e.g. from a TwinCAT session), so
///   factory defaults can never be assumed: a retained 8000:01 = 1 once caused
///   a counter reset at every reference mark and a following error.
///
/// Counter handling
///   The 32-bit hardware counter is accumulated as signed deltas into a
///   64-bit position, so enc-pos never jumps when the counter wraps.
///   enc-pos starts at zero when the driver is loaded.
///   enc-index-c-enable follows the LinuxCNC index-enable convention
///   (joint.N.index-enable / spindle.N.index-enable): set it TRUE to arm the
///   C-track latch; the driver resets enc-count/enc-pos to zero at the latched
///   reference mark and clears the pin.
///   Do NOT combine enc-index-c-enable with enableCReset: a hardware counter
///   reset looks like a large position jump to the driver.
///
/// LinuxCNC configuration (same for EL5021, EP5101 and EL5101-32)
///   HAL:
///     setp lcec.m0.enc-y.enc-pos-scale [JOINT_1]ENCODER_SCALE
///     net y-pos    lcec.m0.enc-y.enc-pos => joint.1.motor-pos-fb pid.y.feedback
///     net y-idx-en joint.1.index-enable <=> lcec.m0.enc-y.enc-index-c-enable
///     net y-idx-en => pid.y.index-enable
///   INI:
///     HOME_USE_INDEX              = YES
///     HOME_INDEX_NO_ENCODER_RESET = NO
///
/// Differences to the EP5101 / EL5101-32 hardware
///   - Pins without a counterpart on the EL5021 do not exist (external latch,
///     gate, inputs A/B, open circuit per track, overflow/underflow,
///     extrapolation stall, frequency, period). See the commented-out lines in
///     the pin table; nets using them must be commented out in the HAL file.
///   - enc-open-circuit carries the amplitude error (6001:05), which is also
///     raised when no encoder is connected. enc-amplitude-error is the same bit.
///   - modParams without a counterpart are accepted and ignored (info message).
///   - Additional pins: enc-frequency-error, enc-amplitude-error and their
///     counters. For interchangeable HAL files use enc-error, which is the
///     summary of all encoder faults on every one of the three drivers.
///   - enc-status-raw has a different bit layout.
///   - <dcConf> in ethercat-conf.xml is specific to the terminal.

#include "../lcec.h"

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(arr) (sizeof(arr) / sizeof((arr)[0]))
#endif

/* ======================================================================
 * Device definition
 * ====================================================================== */
#define EL5021_PID        0x139D3052
#define EL5021_0090_PID   0x139D9052   /* verify with: ethercat slaves -v */
#define OBJ_SET           0x8000       /* ENC Settings        */
#define OBJ_SET_SC        0x8001       /* ENC SinCos Settings */
#define OBJ_DIAG          0xA000       /* ENC Diag data       */

/* Consecutive failed diagnostic SDO reads before polling of that object
 * is suspended for SDO_BACKOFF_INTERVALS read intervals. Failures are
 * usually transient (e.g. "ethercat upload" from the command line sharing
 * the mailbox), so polling is never stopped permanently. Only the first
 * failure of a series is logged; a successful read re-arms the message.  */
#define SDO_MAX_ERRORS         3
#define SDO_BACKOFF_INTERVALS 60   /* 60 x 1 s at 1 kHz */

/* Read diagnostic SDOs every N servo cycles (1000 @ 1 kHz = once per second). */
#define SDO_READ_INTERVAL 1000

/* ======================================================================
 * Defaults (Beckhoff factory values) used when a modParam is absent.
 * They are always written to the terminal, see file header.
 * ====================================================================== */
#define DEF_ENABLE_C_RESET         0  /* 8000:01 */
#define DEF_REVERSION_OF_ROTATION  0  /* 8000:0E */
#define DEF_ENABLE_FREQ_ERROR      1  /* 8001:01 */
#define DEF_ENABLE_AMP_ERROR       1  /* 8001:02 */
#define DEF_ANALOG_RESOLUTION     10  /* 8001:11 10 bit, fmax = 250 kHz */

/* ======================================================================
 * modParam IDs
 * ====================================================================== */
enum {
  MP_ENABLE_C_RESET = 0,
  MP_REVERSION_OF_ROTATION,
  MP_ENABLE_FREQ_ERROR,
  MP_ENABLE_AMP_ERROR,
  MP_ANALOG_RESOLUTION,
  MP_IGNORED,               /* EP5101 / EL5101-32 settings, no counterpart */
};

#define IGNORED_DOC "Accepted for EP5101/EL5101-32 compatibility, no effect on EL5021"

static const lcec_modparam_desc_t lcec_el5021_modparams[] = {
  {"enableCReset",          MP_ENABLE_C_RESET,        MODPARAM_TYPE_BIT, "false",
    "8000:01 Hardware counter reset via C input"},
  {"reversionOfRotation",   MP_REVERSION_OF_ROTATION, MODPARAM_TYPE_BIT, "false",
    "8000:0E Reverse counting direction"},
  {"enableFrequencyError",  MP_ENABLE_FREQ_ERROR,     MODPARAM_TYPE_BIT, "true",
    "8001:01 Frequency error detection"},
  {"enableAmplitudeError",  MP_ENABLE_AMP_ERROR,      MODPARAM_TYPE_BIT, "true",
    "8001:02 Amplitude error detection"},
  {"analogResolution",      MP_ANALOG_RESOLUTION,     MODPARAM_TYPE_U32, "10",
    "8001:11 Resolution per signal period in bits (10 bit: fmax = 250 kHz)"},
  /* lcec aborts on unknown modParams, so the names of the other two drivers
   * have to be known here to keep the XML interchangeable. */
  {"enableFrequency",        MP_IGNORED, MODPARAM_TYPE_BIT, "false", IGNORED_DOC},
  {"enablePeriod",           MP_IGNORED, MODPARAM_TYPE_BIT, "false", IGNORED_DOC},
  {"enableExtReset",         MP_IGNORED, MODPARAM_TYPE_BIT, "false", IGNORED_DOC},
  {"enableUpDown",           MP_IGNORED, MODPARAM_TYPE_BIT, "false", IGNORED_DOC},
  {"gatePolarity",           MP_IGNORED, MODPARAM_TYPE_U32, "0", IGNORED_DOC},
  {"disableFilter",          MP_IGNORED, MODPARAM_TYPE_BIT, "false", IGNORED_DOC},
  {"enableMicroInc",         MP_IGNORED, MODPARAM_TYPE_BIT, "false", IGNORED_DOC},
  {"openCircuitDetection",   MP_IGNORED, MODPARAM_TYPE_BIT, "false", IGNORED_DOC},
  {"openCircuitDetectionC",  MP_IGNORED, MODPARAM_TYPE_BIT, "false", IGNORED_DOC},
  {"extResetPolarity",       MP_IGNORED, MODPARAM_TYPE_BIT, "true", IGNORED_DOC},
  {"freqWindow",             MP_IGNORED, MODPARAM_TYPE_U32, "10000", IGNORED_DOC},
  {"freqScaling",            MP_IGNORED, MODPARAM_TYPE_U32, "100", IGNORED_DOC},
  {"periodScaling",          MP_IGNORED, MODPARAM_TYPE_U32, "100", IGNORED_DOC},
  {"freqResolution",         MP_IGNORED, MODPARAM_TYPE_U32, "100", IGNORED_DOC},
  {"periodResolution",       MP_IGNORED, MODPARAM_TYPE_U32, "100", IGNORED_DOC},
  {"freqWaitTime",           MP_IGNORED, MODPARAM_TYPE_U32, "1600", IGNORED_DOC},
  {NULL},
};

static int lcec_el5021_init(int comp_id, lcec_slave_t *slave);
static void lcec_el5021_read(lcec_slave_t *slave, long period);
static void lcec_el5021_write(lcec_slave_t *slave, long period);

static lcec_typelist_t types[] = {
  {"EL5021",      LCEC_BECKHOFF_VID, EL5021_PID,      0, NULL,
    lcec_el5021_init, lcec_el5021_modparams},
  {"EL5021-0090", LCEC_BECKHOFF_VID, EL5021_0090_PID, 0, NULL,
    lcec_el5021_init, lcec_el5021_modparams},
  {NULL},
};
ADD_TYPES(types);

/* ======================================================================
 * Status word (0x1A00 bits 0..15) and control word (0x1600 bits 0..15)
 * ====================================================================== */
#define STS_LATCH_C_VALID    (1u <<  0)  /* 6000:01 */
#define STS_SET_CNT_DONE     (1u <<  2)  /* 6000:03 */
#define STS_FREQ_ERROR       (1u <<  3)  /* 6001:04 */
#define STS_AMP_ERROR        (1u <<  4)  /* 6001:05 */
#define STS_INPUT_C          (1u << 10)  /* 6000:0B */
#define STS_SYNC_ERROR       (1u << 13)  /* 6000:0E */
#define STS_TXPDO_STATE      (1u << 14)  /* 6000:0F */
#define STS_TXPDO_TOGGLE     (1u << 15)  /* 6000:10 */

#define CTRL_ENA_LATCH_C     (1u << 0)   /* 7000:01 */
#define CTRL_SET_COUNTER     (1u << 2)   /* 7000:03 */

/* ======================================================================
 * Fixed PDO mappings, read from the terminal. They must match the device bit
 * for bit, otherwise lcec computes wrong offsets.
 * ====================================================================== */
static ec_pdo_entry_info_t lcec_el5021_in_entries[] = {   /* 0x1A00 */
  {0x6000, 0x01,  1},  /* Latch C valid               */
  {0x0000, 0x00,  1},  /* gap                         */
  {0x6000, 0x03,  1},  /* Set counter done            */
  {0x6001, 0x04,  1},  /* Frequency error             */
  {0x6001, 0x05,  1},  /* Amplitude error             */
  {0x0000, 0x00,  5},  /* gap                         */
  {0x6000, 0x0B,  1},  /* Status of input C           */
  {0x0000, 0x00,  2},  /* gap                         */
  {0x6000, 0x0E,  1},  /* Sync error                  */
  {0x6000, 0x0F,  1},  /* TxPDO State                 */
  {0x6000, 0x10,  1},  /* TxPDO Toggle                */
  {0x6000, 0x11, 32},  /* Counter value               */
  {0x6000, 0x12, 32},  /* Latch value                 */
};

static ec_pdo_entry_info_t lcec_el5021_out_entries[] = {  /* 0x1600 */
  {0x7000, 0x01,  1},  /* Enable latch C              */
  {0x0000, 0x00,  1},  /* gap                         */
  {0x7000, 0x03,  1},  /* Set counter                 */
  {0x0000, 0x00, 13},  /* gap                         */
  {0x7000, 0x11, 32},  /* Set counter value           */
};

static ec_pdo_info_t lcec_el5021_pdos_in[] = {
  {0x1A00, ARRAY_SIZE(lcec_el5021_in_entries), lcec_el5021_in_entries},
};

static ec_pdo_info_t lcec_el5021_pdos_out[] = {
  {0x1600, ARRAY_SIZE(lcec_el5021_out_entries), lcec_el5021_out_entries},
};

static ec_sync_info_t lcec_el5021_syncs[] = {
  {0, EC_DIR_OUTPUT, 0, NULL},
  {1, EC_DIR_INPUT,  0, NULL},
  {2, EC_DIR_OUTPUT, ARRAY_SIZE(lcec_el5021_pdos_out), lcec_el5021_pdos_out},
  {3, EC_DIR_INPUT,  ARRAY_SIZE(lcec_el5021_pdos_in),  lcec_el5021_pdos_in},
  {0xFF},
};

/* ======================================================================
 * HAL data
 * ====================================================================== */
typedef struct {
  /* HAL pins: control (IO / IN) */
  hal_bit_t *ena_latch_c;        /* enc-index-c-enable        IO */
  hal_bit_t *reset;              /* enc-reset                 IN */
  hal_bit_t *set_raw_count;      /* enc-set-raw-count         IO */
  hal_s32_t *set_raw_count_val;  /* enc-set-raw-count-val     IN */
  hal_float_t *pos_scale;        /* enc-pos-scale             IO */

  /* HAL pins: status bits */
  hal_bit_t *latch_c_valid;
  hal_bit_t *set_cnt_done;
  hal_bit_t *open_circuit;       /* 6001:05, same bit as amplitude_error */
  hal_bit_t *input_c;
  hal_bit_t *sync_error;
  hal_bit_t *txpdo_state;
  hal_bit_t *txpdo_toggle;
  hal_bit_t *error;              /* summary: frequency | amplitude | txpdo state | sync error */

  /* HAL pins: EL5021 only */
  hal_bit_t *frequency_error;      /* 6001:04 */
  hal_bit_t *amplitude_error;      /* 6001:05 */
  hal_u32_t *frequency_error_cnt;  /* A000:11 */
  hal_u32_t *amplitude_error_cnt;  /* A000:12 */

  /* HAL pins: values */
  hal_u32_t *status_raw;
  hal_s32_t *raw_count;
  hal_s32_t *raw_latch;
  hal_s32_t *count;
  hal_float_t *pos;
  hal_float_t *velocity;         /* signed, units/s, filtered            */
  hal_float_t *velocity_tc;      /* IO: filter time constant [s]         */

  /* PDO offsets */
  unsigned int status_os, status_bp;
  unsigned int count_os;
  unsigned int latch_os;
  unsigned int ctrl_os, ctrl_bp;
  unsigned int setval_os;

  /* Diagnostic SDO requests A000:11 / A000:12 */
  ec_sdo_request_t *sdo_diag[2];
  unsigned int      sdo_err_cnt[2];
  unsigned int      sdo_backoff[2];
  int               sdo_quiet[2];
  unsigned int      sdo_read_timer;

  /* Velocity estimation (independent of latch/reset handling) */
  uint32_t vel_last_raw;
  int      vel_valid;
  double   vel_filt;

  /* Latch handshake: after a latch was taken, the enable bit is held low
   * until the terminal has cleared its "latch valid" flag, so a re-armed
   * latch can never pick up a stale latch value.                          */
  int      latch_c_block;

  /* Internal state */
  uint32_t last_raw;
  int64_t  accum;
  int      do_init;
  int      last_operational;
  int      layout_checked;
  double   scale;
  double   old_scale;
} lcec_el5021_data_t;

/* Lines commented out are EP5101 / EL5101-32 pins that do not exist on the
 * EL5021. Nets using them have to be commented out in the HAL file as well. */
static const lcec_pindesc_t slave_pins[] = {
  /* control */
  {HAL_BIT,   HAL_IO,  offsetof(lcec_el5021_data_t, ena_latch_c),       "%s.%s.%s.enc-index-c-enable"},
  /* {HAL_BIT,   HAL_IO,  offsetof(lcec_el5021_data_t, ena_latch_ext_pos), "%s.%s.%s.enc-index-ext-pos-enable"}, */
  /* {HAL_BIT,   HAL_IO,  offsetof(lcec_el5021_data_t, ena_latch_ext_neg), "%s.%s.%s.enc-index-ext-neg-enable"}, */
  {HAL_BIT,   HAL_IN,  offsetof(lcec_el5021_data_t, reset),             "%s.%s.%s.enc-reset"},
  {HAL_BIT,   HAL_IO,  offsetof(lcec_el5021_data_t, set_raw_count),     "%s.%s.%s.enc-set-raw-count"},
  {HAL_S32,   HAL_IN,  offsetof(lcec_el5021_data_t, set_raw_count_val), "%s.%s.%s.enc-set-raw-count-val"},
  {HAL_FLOAT, HAL_IO,  offsetof(lcec_el5021_data_t, pos_scale),         "%s.%s.%s.enc-pos-scale"},
  /* status bits */
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, latch_c_valid),     "%s.%s.%s.enc-latch-c-valid"},
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, latch_ext_valid),   "%s.%s.%s.enc-latch-ext-valid"}, */
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, set_cnt_done),      "%s.%s.%s.enc-set-count-done"},
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, underflow),         "%s.%s.%s.enc-underflow"}, */
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, overflow),          "%s.%s.%s.enc-overflow"}, */
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, inext),             "%s.%s.%s.enc-inext"}, */
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, open_circuit),      "%s.%s.%s.enc-open-circuit"},
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, extrap_stall),      "%s.%s.%s.enc-extrap-stall"}, */
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, input_a),           "%s.%s.%s.enc-input-a"}, */
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, input_b),           "%s.%s.%s.enc-input-b"}, */
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, input_c),           "%s.%s.%s.enc-input-c"},
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, input_gate),        "%s.%s.%s.enc-input-gate"}, */
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, ext_latch_status),  "%s.%s.%s.enc-ext-latch-status"}, */
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, sync_error),        "%s.%s.%s.enc-sync-error"},
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, txpdo_state),       "%s.%s.%s.enc-txpdo-state"},
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, txpdo_toggle),      "%s.%s.%s.enc-txpdo-toggle"},
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, error),             "%s.%s.%s.enc-error"},
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, open_circuit_a),    "%s.%s.%s.enc-open-circuit-a"}, */
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, open_circuit_b),    "%s.%s.%s.enc-open-circuit-b"}, */
  /* {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, open_circuit_c),    "%s.%s.%s.enc-open-circuit-c"}, */
  /* EL5021 only */
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, frequency_error),     "%s.%s.%s.enc-frequency-error"},
  {HAL_BIT,   HAL_OUT, offsetof(lcec_el5021_data_t, amplitude_error),     "%s.%s.%s.enc-amplitude-error"},
  {HAL_U32,   HAL_OUT, offsetof(lcec_el5021_data_t, frequency_error_cnt), "%s.%s.%s.enc-frequency-error-count"},
  {HAL_U32,   HAL_OUT, offsetof(lcec_el5021_data_t, amplitude_error_cnt), "%s.%s.%s.enc-amplitude-error-count"},
  /* values */
  {HAL_U32,   HAL_OUT, offsetof(lcec_el5021_data_t, status_raw),        "%s.%s.%s.enc-status-raw"},
  {HAL_S32,   HAL_OUT, offsetof(lcec_el5021_data_t, raw_count),         "%s.%s.%s.enc-raw-count"},
  {HAL_S32,   HAL_OUT, offsetof(lcec_el5021_data_t, raw_latch),         "%s.%s.%s.enc-raw-latch"},
  {HAL_S32,   HAL_OUT, offsetof(lcec_el5021_data_t, count),             "%s.%s.%s.enc-count"},
  {HAL_FLOAT, HAL_OUT, offsetof(lcec_el5021_data_t, pos),               "%s.%s.%s.enc-pos"},
  {HAL_FLOAT, HAL_OUT, offsetof(lcec_el5021_data_t, velocity),          "%s.%s.%s.enc-velocity"},
  {HAL_FLOAT, HAL_IO,  offsetof(lcec_el5021_data_t, velocity_tc),       "%s.%s.%s.enc-velocity-tc"},
  /* {HAL_U32,   HAL_OUT, offsetof(lcec_el5021_data_t, raw_frequency),     "%s.%s.%s.enc-raw-freq"}, */
  /* {HAL_FLOAT, HAL_OUT, offsetof(lcec_el5021_data_t, frequency),         "%s.%s.%s.enc-frequency"}, */
  /* {HAL_U32,   HAL_OUT, offsetof(lcec_el5021_data_t, raw_period),        "%s.%s.%s.enc-raw-period"}, */
  /* {HAL_FLOAT, HAL_OUT, offsetof(lcec_el5021_data_t, period),            "%s.%s.%s.enc-period"}, */
  {HAL_TYPE_UNSPECIFIED, HAL_DIR_UNSPECIFIED, -1, NULL},
};

/* ======================================================================
 * Helpers
 * ====================================================================== */
static void lcec_el5021_write8(lcec_slave_t *slave, uint16_t idx, uint8_t sidx, uint8_t val, const char *name) {
  if (lcec_write_sdo8(slave, idx, sidx, val) != 0) {
    rtapi_print_msg(RTAPI_MSG_WARN,
      LCEC_MSG_PFX "slave %s.%s: SDO 0x%04X:%02X (%s) write failed\n",
      slave->master->name, slave->name, idx, sidx, name);
  }
}

/* Poll one diagnostic SDO request (UINT16) and re-trigger it.
 * Returns the number of read intervals to skip (0 = keep polling).       */
static unsigned int lcec_el5021_poll_sdo(lcec_slave_t *slave, ec_sdo_request_t *req,
                                hal_u32_t *pin, uint8_t sidx,
                                unsigned int *err_cnt, int *quiet) {
  switch (ecrt_sdo_request_state(req)) {
    case EC_REQUEST_SUCCESS:
      *pin = EC_READ_U16(ecrt_sdo_request_data(req));
      *err_cnt = 0;
      *quiet   = 0;
      ecrt_sdo_request_read(req);
      break;
    case EC_REQUEST_UNUSED:
      ecrt_sdo_request_read(req);
      break;
    case EC_REQUEST_BUSY:
      break;
    case EC_REQUEST_ERROR:
      if (!*quiet) {
        rtapi_print_msg(RTAPI_MSG_WARN,
          LCEC_MSG_PFX "SDO read failed on 0x%04X:%02X for slave %s.%s - retrying\n",
          OBJ_DIAG, sidx, slave->master->name, slave->name);
        *quiet = 1;
      }
      ecrt_sdo_request_read(req);
      if (++(*err_cnt) >= SDO_MAX_ERRORS) {
        *err_cnt = 0;
        return SDO_BACKOFF_INTERVALS;
      }
      break;
  }
  return 0;
}

/* ======================================================================
 * Init
 * ====================================================================== */
static int lcec_el5021_init(int comp_id, lcec_slave_t *slave) {
  lcec_master_t *master = slave->master;
  lcec_el5021_data_t *hal_data;
  lcec_slave_modparam_t *p;
  int err, i;

  /* Settings with defaults, overridden by XML modParams */
  int cfg_c_reset    = DEF_ENABLE_C_RESET;
  int cfg_reversion  = DEF_REVERSION_OF_ROTATION;
  int cfg_freq_error = DEF_ENABLE_FREQ_ERROR;
  int cfg_amp_error  = DEF_ENABLE_AMP_ERROR;
  int cfg_resolution = DEF_ANALOG_RESOLUTION;
  int ignored        = 0;

  slave->proc_read  = lcec_el5021_read;
  slave->proc_write = lcec_el5021_write;

  hal_data = LCEC_HAL_ALLOCATE(lcec_el5021_data_t);
  slave->hal_data  = hal_data;
  slave->sync_info = lcec_el5021_syncs;

  /* --- Collect modParams --- */
  for (p = slave->modparams; p != NULL && p->id >= 0; p++) {
    switch (p->id) {
      case MP_ENABLE_C_RESET:        cfg_c_reset    = p->value.bit ? 1 : 0; break;
      case MP_REVERSION_OF_ROTATION: cfg_reversion  = p->value.bit ? 1 : 0; break;
      case MP_ENABLE_FREQ_ERROR:     cfg_freq_error = p->value.bit ? 1 : 0; break;
      case MP_ENABLE_AMP_ERROR:      cfg_amp_error  = p->value.bit ? 1 : 0; break;
      case MP_ANALOG_RESOLUTION:     cfg_resolution = (int)(p->value.u32 & 0xFF); break;
      case MP_IGNORED:               ignored++; break;
      default:
        rtapi_print_msg(RTAPI_MSG_WARN,
          LCEC_MSG_PFX "unknown modParam id %d for slave %s.%s\n",
          p->id, master->name, slave->name);
        break;
    }
  }

  if (ignored) {
    rtapi_print_msg(RTAPI_MSG_INFO,
      LCEC_MSG_PFX "slave %s.%s: %d modParam(s) without effect on EL5021 ignored\n",
      master->name, slave->name, ignored);
  }

  /* --- PDO entry registration --- */
  lcec_pdo_init(slave, 0x6000, 0x01, &hal_data->status_os, &hal_data->status_bp);
  lcec_pdo_init(slave, 0x6000, 0x11, &hal_data->count_os,  NULL);
  lcec_pdo_init(slave, 0x6000, 0x12, &hal_data->latch_os,  NULL);
  lcec_pdo_init(slave, 0x7000, 0x01, &hal_data->ctrl_os,   &hal_data->ctrl_bp);
  lcec_pdo_init(slave, 0x7000, 0x11, &hal_data->setval_os, NULL);

  /* --- HAL pins --- */
  if ((err = lcec_pin_newf_list(hal_data, slave_pins, LCEC_MODULE_NAME, master->name, slave->name)) != 0) {
    return err;
  }

  /* hal_malloc() memory is not guaranteed zeroed */
  *(hal_data->pos_scale)  = 1.0;
  hal_data->old_scale     = 2.0;   /* force scale update in first read */
  hal_data->scale         = 1.0;
  hal_data->do_init          = 1;
  hal_data->last_operational = 0;
  hal_data->layout_checked   = 0;
  hal_data->accum            = 0;
  hal_data->last_raw         = 0;
  hal_data->sdo_read_timer   = 0;
  *(hal_data->velocity_tc)   = 0.01;
  hal_data->vel_valid        = 0;
  hal_data->vel_filt         = 0.0;
  hal_data->vel_last_raw     = 0;
  hal_data->latch_c_block    = 0;

  /* --- ENC settings: always written, see file header --- */
  lcec_el5021_write8(slave, OBJ_SET,    0x01, cfg_c_reset,    "enableCReset");
  lcec_el5021_write8(slave, OBJ_SET,    0x0E, cfg_reversion,  "reversionOfRotation");
  lcec_el5021_write8(slave, OBJ_SET_SC, 0x01, cfg_freq_error, "enableFrequencyError");
  lcec_el5021_write8(slave, OBJ_SET_SC, 0x02, cfg_amp_error,  "enableAmplitudeError");
  lcec_el5021_write8(slave, OBJ_SET_SC, 0x11, cfg_resolution, "analogResolution");

  /* --- Diagnostic SDO requests A000:11 / A000:12 (error counters) --- */
  for (i = 0; i < 2; i++) {
    hal_data->sdo_err_cnt[i] = 0;
    hal_data->sdo_backoff[i] = 0;
    hal_data->sdo_quiet[i]   = 0;
    if (!(hal_data->sdo_diag[i] = ecrt_slave_config_create_sdo_request(slave->config, OBJ_DIAG, 0x11 + i, 2))) {
      rtapi_print_msg(RTAPI_MSG_ERR,
        LCEC_MSG_PFX "ecrt_slave_config_create_sdo_request(0x%04X:%02X) failed for slave %s.%s\n",
        OBJ_DIAG, 0x11 + i, master->name, slave->name);
      return -EIO;
    }
    ecrt_sdo_request_timeout(hal_data->sdo_diag[i], 500);
  }

  return 0;
}

/* ======================================================================
 * Read (EtherCAT -> HAL)
 * ====================================================================== */
static void lcec_el5021_read(lcec_slave_t *slave, long period) {
  lcec_master_t *master = slave->master;
  lcec_el5021_data_t *hal_data = (lcec_el5021_data_t *)slave->hal_data;
  uint8_t *pd = master->process_data;
  uint16_t status;
  uint32_t raw, latch;
  int32_t delta;
  hal_u32_t *cnt_pins[2];
  int i;

  if (!slave->state.operational) {
    hal_data->last_operational = 0;
    hal_data->vel_valid = 0;
    hal_data->latch_c_block = 0;
    return;
  }

  /* One-time sanity check: status/control words must start at bit 0 */
  if (!hal_data->layout_checked) {
    hal_data->layout_checked = 1;
    if (hal_data->status_bp != 0 || hal_data->ctrl_bp != 0) {
      rtapi_print_msg(RTAPI_MSG_ERR,
        LCEC_MSG_PFX "slave %s.%s: unexpected PDO layout (status bp=%u, ctrl bp=%u), check 'ethercat pdos'\n",
        master->name, slave->name, hal_data->status_bp, hal_data->ctrl_bp);
    }
  }

  /* Scale update, avoid division by zero */
  if (*(hal_data->pos_scale) != hal_data->old_scale) {
    if (*(hal_data->pos_scale) < 1e-20 && *(hal_data->pos_scale) > -1e-20) {
      *(hal_data->pos_scale) = 1.0;
    }
    hal_data->old_scale = *(hal_data->pos_scale);
    hal_data->scale = 1.0 / *(hal_data->pos_scale);
  }

  status = EC_READ_U16(&pd[hal_data->status_os]);
  raw    = EC_READ_U32(&pd[hal_data->count_os]);
  latch  = EC_READ_U32(&pd[hal_data->latch_os]);

  /* Status bits */
  *(hal_data->status_raw)       = status;
  *(hal_data->latch_c_valid)    = (status & STS_LATCH_C_VALID)   ? 1 : 0;
  *(hal_data->set_cnt_done)     = (status & STS_SET_CNT_DONE)    ? 1 : 0;
  *(hal_data->input_c)          = (status & STS_INPUT_C)         ? 1 : 0;
  *(hal_data->frequency_error)  = (status & STS_FREQ_ERROR)      ? 1 : 0;
  *(hal_data->amplitude_error)  = (status & STS_AMP_ERROR)       ? 1 : 0;
  /* The amplitude error is also raised when no encoder is connected, so it
   * serves as the open circuit detection of this terminal. */
  *(hal_data->open_circuit)     = *(hal_data->amplitude_error);
  *(hal_data->sync_error)       = (status & STS_SYNC_ERROR)      ? 1 : 0;
  *(hal_data->txpdo_state)      = (status & STS_TXPDO_STATE)     ? 1 : 0;
  *(hal_data->txpdo_toggle)     = (status & STS_TXPDO_TOGGLE)    ? 1 : 0;
  *(hal_data->error) = (status & (STS_FREQ_ERROR | STS_AMP_ERROR | STS_TXPDO_STATE | STS_SYNC_ERROR)) ? 1 : 0;

  *(hal_data->raw_count) = (hal_s32_t)raw;

  /* Signed velocity from the hardware counter delta, first-order low-pass.
   * Uses its own reference so index latch / enc-reset do not disturb it;
   * the cycle in which a counter preset is acknowledged is skipped.       */
  {
    int jump = *(hal_data->set_raw_count) && (status & STS_SET_CNT_DONE);
    if (hal_data->vel_valid && !jump && period > 0) {
      double dt = (double)period * 1e-9;
      double tc = *(hal_data->velocity_tc);
      double v  = (double)(int32_t)(raw - hal_data->vel_last_raw) * hal_data->scale / dt;
      if (tc < 0.0) tc = 0.0;
      hal_data->vel_filt += (v - hal_data->vel_filt) * dt / (tc + dt);
    }
    hal_data->vel_last_raw = raw;
    hal_data->vel_valid    = 1;
    *(hal_data->velocity)  = hal_data->vel_filt;
  }

  /* (Re)start: take current counter as reference without moving enc-count */
  if (!hal_data->last_operational) {
    hal_data->last_raw = raw;
  }
  hal_data->last_operational = 1;

  /* Initialization / reset: enc-count = 0 */
  if (hal_data->do_init || *(hal_data->reset)) {
    hal_data->do_init  = 0;
    hal_data->last_raw = raw;
    hal_data->accum    = 0;
  }

  /* Counter preset acknowledged: counter jumped to set value, keep enc-count continuous */
  if (*(hal_data->set_raw_count) && (status & STS_SET_CNT_DONE)) {
    hal_data->last_raw = raw;
    *(hal_data->set_raw_count) = 0;
  }

  /* Release latch block once the terminal has cleared "latch valid" */
  if (hal_data->latch_c_block && !(status & STS_LATCH_C_VALID)) hal_data->latch_c_block = 0;

  /* Index: enc-count = 0 at the latched position */
  if (*(hal_data->ena_latch_c) && !hal_data->latch_c_block && (status & STS_LATCH_C_VALID)) {
    *(hal_data->raw_latch) = (hal_s32_t)latch;
    hal_data->last_raw = latch;
    hal_data->accum    = 0;
    *(hal_data->ena_latch_c) = 0;
    hal_data->latch_c_block  = 1;
  }

  /* Wrap-safe delta of the 32-bit counter, accumulated in 64 bit */
  delta = (int32_t)(raw - hal_data->last_raw);
  hal_data->last_raw = raw;
  hal_data->accum += delta;

  *(hal_data->count) = (hal_s32_t)hal_data->accum;
  *(hal_data->pos)   = (double)hal_data->accum * hal_data->scale;

  /* Diagnostic SDO reads, throttled */
  if (++hal_data->sdo_read_timer >= SDO_READ_INTERVAL) {
    hal_data->sdo_read_timer = 0;
    cnt_pins[0] = hal_data->frequency_error_cnt;
    cnt_pins[1] = hal_data->amplitude_error_cnt;
    for (i = 0; i < 2; i++) {
      if (hal_data->sdo_backoff[i]) {
        hal_data->sdo_backoff[i]--;
        continue;
      }
      hal_data->sdo_backoff[i] = lcec_el5021_poll_sdo(slave, hal_data->sdo_diag[i], cnt_pins[i],
                                        (uint8_t)(0x11 + i), &hal_data->sdo_err_cnt[i],
                                        &hal_data->sdo_quiet[i]);
    }
  }
}

/* ======================================================================
 * Write (HAL -> EtherCAT)
 * ====================================================================== */
static void lcec_el5021_write(lcec_slave_t *slave, long period) {
  lcec_el5021_data_t *hal_data = (lcec_el5021_data_t *)slave->hal_data;
  uint8_t *pd = slave->master->process_data;
  uint16_t ctrl = 0;

  if (!slave->state.operational) return;

  if (*(hal_data->ena_latch_c) && !hal_data->latch_c_block) ctrl |= CTRL_ENA_LATCH_C;
  if (*(hal_data->set_raw_count))                           ctrl |= CTRL_SET_COUNTER;

  /* Bits 1 and 3..15 are gap bits in 0x1600 and are written as zero */
  EC_WRITE_U16(&pd[hal_data->ctrl_os], ctrl);
  EC_WRITE_S32(&pd[hal_data->setval_os], *(hal_data->set_raw_count_val));
}
