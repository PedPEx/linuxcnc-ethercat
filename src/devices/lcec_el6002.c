//
//    Copyright (C) 2026 The LinuxCNC EtherCAT authors
//
//    CUSE and termios handling modelled on lcec_el6021.c.
//
//    This program is free software; you can redistribute it and/or modify
//    it under the terms of the GNU General Public License as published by
//    the Free Software Foundation; either version 2 of the License, or
//    (at your option) any later version.
//
//    This program is distributed in the hope that it will be useful,
//    but WITHOUT ANY WARRANTY; without even the implied warranty of
//    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
//    GNU General Public License for more details.
//
//    You should have received a copy of the GNU General Public License
//    along with this program; if not, write to the Free Software
//    Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301 USA
//

/// @file
/// @brief Driver for the Beckhoff EL6002 two-channel RS232 terminal
///
/// Each channel is exposed as a character device through CUSE, by default
/// /dev/lcec-<master>-<slave>-ch1 and -ch2, so mb2hal, pyserial, minicom
/// etc. can use it like any serial port.  See documentation/el6002.md.
///
/// Process data per channel (PDO 0x1604/0x1605 and 0x1A04/0x1A05, fixed
/// mapping): one 16-bit control/status word followed by 22 data bytes.
///
///   Control word 0x70n1:01          Status word 0x60n1:01
///     bit 0     transmit request      bit 0     transmit accepted
///     bit 1     receive accepted      bit 1     receive request
///     bit 2     init request          bit 2     init accepted
///     bit 3     send continuous       bit 3     buffer full
///                                     bit 4..6  parity, framing, overrun error
///     bit 8..15 output length         bit 8..15 input length
///
/// Bits 0 and 1 are toggles: a request is pending while request and accepted
/// differ.
///
/// Threads: the realtime thread runs the handshake and never takes a lock.
/// Per channel, a session thread serves the character device and a notify
/// thread completes blocking reads and wakes up poll()/select().

#include <errno.h>
#include <fcntl.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../lcec.h"
#include "lcec_el6021_cfg.h"  // baud/frame tables, termios mapping (same SDO values)

#ifdef LCEC_HAVE_CUSE
#define FUSE_USE_VERSION 31

#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <sys/eventfd.h>
#include <sys/fsuid.h>
#include <sys/ioctl.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#include <cuse_lowlevel.h>
#include <fuse_opt.h>

// ioctl numbers (asm-generic), <asm/termbits.h> conflicts with <termios.h>
#define EL6002_TCGETS2  0x802c542a
#define EL6002_TCSETS2  0x402c542b
#define EL6002_TCSETSW2 0x402c542c
#define EL6002_TCSETSF2 0x402c542d
#endif

#define LCEC_EL6002_PID 0x17723052

#define EL6002_CHANS     2
#define EL6002_DATA_MAX  22    ///< data bytes per process data window
#define EL6002_TX_BUFFER 128   ///< send buffer of the terminal per channel
#define EL6002_RING_SIZE 4096  ///< must be a power of two
#define EL6002_NAME_LEN  (2 * LCEC_CONF_STR_MAXLEN + 16)

// control word / status word
#define EL6002_TOGGLE_TX    0x0001
#define EL6002_TOGGLE_RX    0x0002
#define EL6002_INIT         0x0004
#define EL6002_SW_FULL      0x0008
#define EL6002_SW_PARITY    0x0010
#define EL6002_SW_FRAMING   0x0020
#define EL6002_SW_OVERRUN   0x0040

// settings object 0x80n0
#define EL6002_SUB_RTSCTS 0x01
#define EL6002_SUB_BAUD   0x11
#define EL6002_SUB_FRAME  0x15

// modParam ids: base + 0x10 * channel
#define M_BAUD    0x01
#define M_FRAME   0x02
#define M_RTSCTS  0x03
#define M_TTYNAME 0x04

/// Values of the ser-state pin.
enum {
  EL6002_DOWN = 0,      ///< slave not in OP
  EL6002_SETTINGS = 1,  ///< writing baud rate, frame or RTS/CTS
  EL6002_INITIALIZE = 2,
  EL6002_READY = 3,
};

/// Serial settings, as the terminal's SDO values.
typedef struct {
  uint8_t baud;
  uint8_t frame;
  uint8_t rtscts;
} el6002_cfg_t;

/// Lock-free byte queue with one writer and one reader.
typedef struct {
  uint8_t buf[EL6002_RING_SIZE];
  _Atomic uint32_t head;  // advanced by the writer
  _Atomic uint32_t tail;  // advanced by the reader
} el6002_ring_t;

#ifdef LCEC_HAVE_CUSE
#define EL6002_MAX_READS 4

/// A blocking read() that waits for data.
typedef struct {
  fuse_req_t req;  // NULL: slot unused
  size_t size;
  int64_t deadline;  // CLOCK_MONOTONIC ns, 0: none
  int interrupted;
} el6002_pending_read_t;
#endif

/// State shared between the realtime thread and the character device.
/// Lives on the heap; only the HAL pins need HAL memory.
typedef struct {
  char tty_name[EL6002_NAME_LEN];
  el6002_ring_t rx;  // realtime -> application
  el6002_ring_t tx;  // application -> realtime

  // Settings request: the new values apply to bytes queued behind cfg_mark.
  _Atomic uint32_t cfg_want;  // el6002_cfg_pack()
  _Atomic uint32_t cfg_mark;
  _Atomic uint32_t cfg_seq;
  // tcflush(TCOFLUSH): drop everything queued before flush_mark.
  _Atomic uint32_t flush_mark;
  _Atomic uint32_t flush_seq;

  _Atomic int open_count;
  _Atomic int tx_idle;  // terminal has sent everything (estimated)
  int efd;              // wakes up the notify thread

#ifdef LCEC_HAVE_CUSE
  pthread_mutex_t lock;  // everything below, and reading from rx
  lcec_el6021_ktermios_t tio;
  struct fuse_pollhandle *ph;
  int ph_wants_out;
  el6002_pending_read_t reads[EL6002_MAX_READS];

  struct fuse_session *se;
  struct fuse_args args;
  int stop_efd;
  _Atomic int stop;
  int running;
  pthread_t session_thread;
  pthread_t notify_thread;
#endif
} el6002_port_t;

typedef struct {
  // HAL pins
  hal_u32_t *pin_state;
  hal_u32_t *pin_baud;
  hal_u32_t *pin_rx_bytes;
  hal_u32_t *pin_tx_bytes;
  hal_u32_t *pin_parity_errors;
  hal_u32_t *pin_framing_errors;
  hal_u32_t *pin_overrun_errors;
  hal_u32_t *pin_buffer_full;
  hal_bit_t *pin_cfg_error;
  hal_bit_t *pin_tty_open;
  hal_bit_t *pin_reset;

  // PDO offsets
  unsigned int ctrl_os;
  unsigned int tx_os;
  unsigned int status_os;
  unsigned int rx_os;

  el6002_port_t *port;

  // realtime thread only
  int state;
  int init_step;  // 0: requesting, 1: waiting for the terminal to finish
  uint16_t cw;    // our toggle and init bits
  uint16_t sw;    // status word of this cycle
  uint16_t last_sw;
  uint8_t out[EL6002_DATA_MAX];
  uint8_t out_len;
  int inflight;         // a window waits for "transmit accepted"
  int64_t backlog_ns;   // time the terminal still needs for its send buffer
  el6002_cfg_t start;   // written by the master whenever it configures the slave
  el6002_cfg_t cur;     // in the terminal
  el6002_cfg_t target;  // being written
  uint32_t cfg_seen;
  uint32_t flush_seen;
  int cfg_error;
  ec_sdo_request_t *sdo_active;
  uint8_t *sdo_field;  // member of cur that sdo_active updates
  uint8_t sdo_value;
  ec_sdo_request_t *sdo_rtscts;
  ec_sdo_request_t *sdo_baud;
  ec_sdo_request_t *sdo_frame;
  uint32_t rx_bytes, tx_bytes;
  uint32_t parity_errors, framing_errors, overrun_errors, buffer_full;
} el6002_chan_t;

typedef struct {
  el6002_chan_t chans[EL6002_CHANS];
} lcec_el6002_data_t;

static const lcec_pindesc_t slave_pins[] = {
    {HAL_U32, HAL_OUT, offsetof(el6002_chan_t, pin_state), "%s.%s.%s.ch%d.ser-state"},
    {HAL_U32, HAL_OUT, offsetof(el6002_chan_t, pin_baud), "%s.%s.%s.ch%d.ser-baud"},
    {HAL_U32, HAL_OUT, offsetof(el6002_chan_t, pin_rx_bytes), "%s.%s.%s.ch%d.ser-rx-bytes"},
    {HAL_U32, HAL_OUT, offsetof(el6002_chan_t, pin_tx_bytes), "%s.%s.%s.ch%d.ser-tx-bytes"},
    {HAL_U32, HAL_OUT, offsetof(el6002_chan_t, pin_parity_errors), "%s.%s.%s.ch%d.ser-parity-errors"},
    {HAL_U32, HAL_OUT, offsetof(el6002_chan_t, pin_framing_errors), "%s.%s.%s.ch%d.ser-framing-errors"},
    {HAL_U32, HAL_OUT, offsetof(el6002_chan_t, pin_overrun_errors), "%s.%s.%s.ch%d.ser-overrun-errors"},
    {HAL_U32, HAL_OUT, offsetof(el6002_chan_t, pin_buffer_full), "%s.%s.%s.ch%d.ser-buffer-full"},
    {HAL_BIT, HAL_OUT, offsetof(el6002_chan_t, pin_cfg_error), "%s.%s.%s.ch%d.ser-cfg-error"},
    {HAL_BIT, HAL_OUT, offsetof(el6002_chan_t, pin_tty_open), "%s.%s.%s.ch%d.ser-tty-open"},
    {HAL_BIT, HAL_IN, offsetof(el6002_chan_t, pin_reset), "%s.%s.%s.ch%d.ser-reset"},
    {HAL_TYPE_UNSPECIFIED, HAL_DIR_UNSPECIFIED, -1, NULL},
};

// ---------------------------------------------------------------------------
// PDO mapping: fixed in the terminal, must match "ethercat pdos" exactly
// ---------------------------------------------------------------------------

#define EL6002_DATA(idx)                                                                                              \
  {idx, 0x11, 8}, {idx, 0x12, 8}, {idx, 0x13, 8}, {idx, 0x14, 8}, {idx, 0x15, 8}, {idx, 0x16, 8}, {idx, 0x17, 8},     \
      {idx, 0x18, 8}, {idx, 0x19, 8}, {idx, 0x1a, 8}, {idx, 0x1b, 8}, {idx, 0x1c, 8}, {idx, 0x1d, 8}, {idx, 0x1e, 8}, \
      {idx, 0x1f, 8}, {idx, 0x20, 8}, {idx, 0x21, 8}, {idx, 0x22, 8}, {idx, 0x23, 8}, {idx, 0x24, 8}, {idx, 0x25, 8}, \
      {idx, 0x26, 8}

static ec_pdo_entry_info_t lcec_el6002_out_ch1[] = {{0x7001, 0x01, 16}, EL6002_DATA(0x7000)};
static ec_pdo_entry_info_t lcec_el6002_out_ch2[] = {{0x7011, 0x01, 16}, EL6002_DATA(0x7010)};
static ec_pdo_entry_info_t lcec_el6002_in_ch1[] = {{0x6001, 0x01, 16}, EL6002_DATA(0x6000)};
static ec_pdo_entry_info_t lcec_el6002_in_ch2[] = {{0x6011, 0x01, 16}, EL6002_DATA(0x6010)};

static ec_pdo_info_t lcec_el6002_pdos_out[] = {
    {0x1604, 1 + EL6002_DATA_MAX, lcec_el6002_out_ch1},
    {0x1605, 1 + EL6002_DATA_MAX, lcec_el6002_out_ch2},
};

static ec_pdo_info_t lcec_el6002_pdos_in[] = {
    {0x1a04, 1 + EL6002_DATA_MAX, lcec_el6002_in_ch1},
    {0x1a05, 1 + EL6002_DATA_MAX, lcec_el6002_in_ch2},
};

static ec_sync_info_t lcec_el6002_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 2, lcec_el6002_pdos_out, EC_WD_DISABLE},
    {3, EC_DIR_INPUT, 2, lcec_el6002_pdos_in, EC_WD_DISABLE},
    {0xff},
};

// ---------------------------------------------------------------------------
// Type registration
// ---------------------------------------------------------------------------

static int lcec_el6002_init(int comp_id, lcec_slave_t *slave);
static void lcec_el6002_read(lcec_slave_t *slave, long period);
static void lcec_el6002_write(lcec_slave_t *slave, long period);
static void lcec_el6002_cleanup(lcec_slave_t *slave);

#define EL6002_CHAN_MODPARAMS(prefix, base)                                                                                       \
  {prefix "Baud", (base) + M_BAUD, MODPARAM_TYPE_U32, "9600",                                                                     \
      "Startup baud rate, until an application sets its own: 300 600 1200 2400 4800 9600 19200 38400 57600 115200"},              \
      {prefix "DataFrame", (base) + M_FRAME, MODPARAM_TYPE_STRING, "8N1", "Startup data frame, e.g. 8N1, 8E1, 7E1"},              \
      {prefix "RtsCts", (base) + M_RTSCTS, MODPARAM_TYPE_BIT, "false", "Startup RTS/CTS hardware handshake"}, {                   \
    prefix "TtyName", (base) + M_TTYNAME, MODPARAM_TYPE_STRING, NULL, "Name in /dev, default lcec-<master>-<slave>-" prefix \
  }

static const lcec_modparam_desc_t lcec_el6002_modparams[] = {
    EL6002_CHAN_MODPARAMS("ch1", 0x00),
    EL6002_CHAN_MODPARAMS("ch2", 0x10),
    {NULL},
};

static lcec_typelist_t types[] = {
    {"EL6002", LCEC_BECKHOFF_VID, LCEC_EL6002_PID, 0, NULL, lcec_el6002_init, lcec_el6002_modparams},
    {NULL},
};
ADD_TYPES(types);

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

static uint32_t ring_used(el6002_ring_t *r) {
  return atomic_load_explicit(&r->head, memory_order_acquire) - atomic_load_explicit(&r->tail, memory_order_acquire);
}

static uint32_t ring_free(el6002_ring_t *r) { return EL6002_RING_SIZE - ring_used(r); }

/// Writer side. The caller has checked that n bytes fit.
static void ring_put(el6002_ring_t *r, const uint8_t *data, uint32_t n) {
  uint32_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
  for (uint32_t i = 0; i < n; i++) {
    r->buf[(head + i) & (EL6002_RING_SIZE - 1)] = data[i];
  }
  atomic_store_explicit(&r->head, head + n, memory_order_release);
}

/// Reader side. The caller has checked that n bytes are available.
static void ring_get(el6002_ring_t *r, uint8_t *data, uint32_t n) {
  uint32_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);
  for (uint32_t i = 0; i < n; i++) {
    data[i] = r->buf[(tail + i) & (EL6002_RING_SIZE - 1)];
  }
  atomic_store_explicit(&r->tail, tail + n, memory_order_release);
}

/// Reader side: drop everything that is queued.
static void ring_drop(el6002_ring_t *r) {
  atomic_store_explicit(&r->tail, atomic_load_explicit(&r->head, memory_order_acquire), memory_order_release);
}

static uint32_t el6002_cfg_pack(el6002_cfg_t c) { return c.baud | ((uint32_t)c.frame << 8) | ((uint32_t)c.rtscts << 16); }

static el6002_cfg_t el6002_cfg_unpack(uint32_t v) {
  el6002_cfg_t c = {.baud = v & 0xff, .frame = (v >> 8) & 0xff, .rtscts = (v >> 16) & 0xff};
  return c;
}

/// Time of one character on the wire, in ns.
static int64_t el6002_char_ns(el6002_cfg_t c) {
  const lcec_el6021_baud_t *b = lcec_el6021_baud_by_idx(c.baud);
  const lcec_el6021_frame_t *f = lcec_el6021_frame_by_idx(c.frame);
  int bits = (f != NULL) ? 1 + f->data_bits + (f->parity != 'N') + f->stop_bits : 12;
  return bits * 1000000000LL / ((b != NULL) ? b->baud : 300);
}

/// Wake up the notify thread. Never blocks (EFD_NONBLOCK).
static void el6002_kick(el6002_port_t *port) {
  if (port->efd >= 0) {
    uint64_t one = 1;
    ssize_t unused = write(port->efd, &one, sizeof(one));
    (void)unused;
  }
}

#ifdef LCEC_HAVE_CUSE
static int el6002_tty_start(el6002_port_t *port);
static void el6002_tty_stop(el6002_port_t *port);
#endif

// ---------------------------------------------------------------------------
// Initialisation
// ---------------------------------------------------------------------------

static int el6002_parse_modparams(lcec_slave_t *slave, lcec_el6002_data_t *hal_data) {
  for (lcec_slave_modparam_t *p = slave->modparams; p != NULL && p->id >= 0; p++) {
    int ch = p->id >> 4;
    if (ch >= EL6002_CHANS) {
      continue;
    }
    el6002_chan_t *c = &hal_data->chans[ch];

    switch (p->id & 0x0f) {
      case M_BAUD: {
        const lcec_el6021_baud_t *b = lcec_el6021_baud_by_value(p->value.u32);
        if (b == NULL) {
          rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "slave %s.%s: invalid ch%dBaud %u\n", slave->master->name, slave->name, ch + 1,
              p->value.u32);
          return -EINVAL;
        }
        c->start.baud = b->idx;
        break;
      }
      case M_FRAME: {
        const lcec_el6021_frame_t *f = lcec_el6021_frame_by_string(p->value.str);
        if (f == NULL) {
          rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "slave %s.%s: invalid ch%dDataFrame \"%s\"\n", slave->master->name, slave->name,
              ch + 1, p->value.str);
          return -EINVAL;
        }
        c->start.frame = f->idx;
        break;
      }
      case M_RTSCTS:
        c->start.rtscts = p->value.bit ? 1 : 0;
        break;
      case M_TTYNAME:
        snprintf(c->port->tty_name, sizeof(c->port->tty_name), "%s", p->value.str);
        break;
    }
  }
  return 0;
}

static int lcec_el6002_init(int comp_id, lcec_slave_t *slave) {
  lcec_master_t *master = slave->master;
  lcec_el6002_data_t *hal_data;
  int err;
  (void)comp_id;

  hal_data = LCEC_HAL_ALLOCATE(lcec_el6002_data_t);
  memset(hal_data, 0, sizeof(*hal_data));
  slave->hal_data = hal_data;
  slave->proc_read = lcec_el6002_read;
  slave->proc_write = lcec_el6002_write;
  slave->proc_cleanup = lcec_el6002_cleanup;
  slave->sync_info = lcec_el6002_syncs;

  for (int ch = 0; ch < EL6002_CHANS; ch++) {
    el6002_chan_t *c = &hal_data->chans[ch];
    if ((c->port = calloc(1, sizeof(*c->port))) == NULL) {
      return -ENOMEM;
    }
    c->port->efd = -1;
    c->start.baud = lcec_el6021_baud_by_value(9600)->idx;
    c->start.frame = lcec_el6021_frame_by_string("8N1")->idx;
    snprintf(c->port->tty_name, sizeof(c->port->tty_name), "lcec-%s-%s-ch%d", master->name, slave->name, ch + 1);
  }

  if ((err = el6002_parse_modparams(slave, hal_data)) != 0) {
    return err;
  }

  for (int ch = 0; ch < EL6002_CHANS; ch++) {
    el6002_chan_t *c = &hal_data->chans[ch];
    uint16_t offset = 0x10 * ch;
    uint16_t settings = 0x8000 + offset;

    // only characters that are safe in a device node name
    for (char *s = c->port->tty_name; *s != 0; s++) {
      if (!(*s >= 'a' && *s <= 'z') && !(*s >= 'A' && *s <= 'Z') && !(*s >= '0' && *s <= '9') && *s != '-' && *s != '_') {
        *s = '-';
      }
    }

    // Startup settings. lcec_write_sdo8() also registers them with the
    // master, which writes them again after a power cycle of the terminal.
    if (lcec_write_sdo8(slave, settings, EL6002_SUB_RTSCTS, c->start.rtscts) != 0 ||
        lcec_write_sdo8(slave, settings, EL6002_SUB_BAUD, c->start.baud) != 0 ||
        lcec_write_sdo8(slave, settings, EL6002_SUB_FRAME, c->start.frame) != 0) {
      rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "slave %s.%s: failed to write settings of channel %d\n", master->name, slave->name, ch + 1);
      return -EIO;
    }
    c->cur = c->start;
    atomic_store(&c->port->cfg_want, el6002_cfg_pack(c->start));
    atomic_store(&c->port->tx_idle, 1);

    // requests for changes while running
    c->sdo_rtscts = ecrt_slave_config_create_sdo_request(slave->config, settings, EL6002_SUB_RTSCTS, 1);
    c->sdo_baud = ecrt_slave_config_create_sdo_request(slave->config, settings, EL6002_SUB_BAUD, 1);
    c->sdo_frame = ecrt_slave_config_create_sdo_request(slave->config, settings, EL6002_SUB_FRAME, 1);
    if (c->sdo_rtscts == NULL || c->sdo_baud == NULL || c->sdo_frame == NULL) {
      rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "slave %s.%s: failed to create SDO requests\n", master->name, slave->name);
      return -EIO;
    }
    ecrt_sdo_request_timeout(c->sdo_rtscts, 1000);
    ecrt_sdo_request_timeout(c->sdo_baud, 1000);
    ecrt_sdo_request_timeout(c->sdo_frame, 1000);

    // the 22 data bytes are contiguous behind subindex 0x11
    lcec_pdo_init(slave, 0x7001 + offset, 0x01, &c->ctrl_os, NULL);
    lcec_pdo_init(slave, 0x7000 + offset, 0x11, &c->tx_os, NULL);
    lcec_pdo_init(slave, 0x6001 + offset, 0x01, &c->status_os, NULL);
    lcec_pdo_init(slave, 0x6000 + offset, 0x11, &c->rx_os, NULL);

    if ((err = lcec_pin_newf_list(c, slave_pins, LCEC_MODULE_NAME, master->name, slave->name, ch + 1)) != 0) {
      return err;
    }
  }

  // The devices come last, so that nothing above can fail with threads running.
  for (int ch = 0; ch < EL6002_CHANS; ch++) {
#ifdef LCEC_HAVE_CUSE
    el6002_port_t *port = hal_data->chans[ch].port;
    if (el6002_tty_start(port) != 0) {
      rtapi_print_msg(RTAPI_MSG_WARN, LCEC_MSG_PFX "slave %s.%s: /dev/%s is not available\n", master->name, slave->name, port->tty_name);
    }
#else
    rtapi_print_msg(RTAPI_MSG_WARN, LCEC_MSG_PFX "slave %s.%s: built without CUSE support (libfuse3-dev), no serial port for channel %d\n",
        master->name, slave->name, ch + 1);
#endif
  }

  return 0;
}

static void lcec_el6002_cleanup(lcec_slave_t *slave) {
  lcec_el6002_data_t *hal_data = (lcec_el6002_data_t *)slave->hal_data;
  if (hal_data == NULL) {
    return;
  }
  for (int ch = 0; ch < EL6002_CHANS; ch++) {
    el6002_port_t *port = hal_data->chans[ch].port;
    if (port == NULL) {
      continue;
    }
#ifdef LCEC_HAVE_CUSE
    el6002_tty_stop(port);
#endif
    free(port);
    hal_data->chans[ch].port = NULL;
  }
}

// ---------------------------------------------------------------------------
// Realtime: handshake with the terminal
// ---------------------------------------------------------------------------

static void el6002_start_init(el6002_chan_t *c) {
  c->state = EL6002_INITIALIZE;
  c->init_step = 0;
  c->inflight = 0;
  c->out_len = 0;
  c->backlog_ns = 0;
}

/// Write the next setting that differs from the target, or finish with the
/// init that makes the terminal use them.
static void el6002_next_setting(el6002_chan_t *c) {
  c->state = EL6002_SETTINGS;
  if (c->target.rtscts != c->cur.rtscts) {
    c->sdo_active = c->sdo_rtscts;
    c->sdo_field = &c->cur.rtscts;
    c->sdo_value = c->target.rtscts;
  } else if (c->target.baud != c->cur.baud) {
    c->sdo_active = c->sdo_baud;
    c->sdo_field = &c->cur.baud;
    c->sdo_value = c->target.baud;
  } else if (c->target.frame != c->cur.frame) {
    c->sdo_active = c->sdo_frame;
    c->sdo_field = &c->cur.frame;
    c->sdo_value = c->target.frame;
  } else {
    c->sdo_active = NULL;
    el6002_start_init(c);
    return;
  }
  EC_WRITE_U8(ecrt_sdo_request_data(c->sdo_active), c->sdo_value);
  ecrt_sdo_request_write(c->sdo_active);
}

static void el6002_poll_setting(el6002_chan_t *c) {
  switch (ecrt_sdo_request_state(c->sdo_active)) {
    case EC_REQUEST_SUCCESS:
      *c->sdo_field = c->sdo_value;
      el6002_next_setting(c);
      break;
    case EC_REQUEST_ERROR:
      // stay with what the terminal has until the next request
      rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "%s: failed to write serial settings\n", c->port->tty_name);
      c->cfg_error = 1;
      c->sdo_active = NULL;
      el6002_start_init(c);
      break;
    default:
      break;
  }
}

static void el6002_receive(el6002_chan_t *c, const uint8_t *data) {
  if (((c->sw ^ c->cw) & EL6002_TOGGLE_RX) == 0) {
    return;
  }

  uint32_t n = c->sw >> 8;
  if (n > EL6002_DATA_MAX) {
    n = EL6002_DATA_MAX;
  }
  if (atomic_load(&c->port->open_count) > 0) {
    if (ring_free(&c->port->rx) < n) {
      return;  // not accepted yet: the terminal keeps the data
    }
    ring_put(&c->port->rx, data, n);
    el6002_kick(c->port);
  }  // else: nobody listens, drop it like a closed port does
  c->rx_bytes += n;
  c->cw ^= EL6002_TOGGLE_RX;
}

static void el6002_send(el6002_chan_t *c) {
  el6002_port_t *port = c->port;
  int accepted = ((c->sw ^ c->cw) & EL6002_TOGGLE_TX) == 0;
  int64_t char_ns = el6002_char_ns(c->cur);

  uint32_t flush = atomic_load_explicit(&port->flush_seq, memory_order_acquire);
  if (flush != c->flush_seen) {
    uint32_t mark = atomic_load(&port->flush_mark);
    c->flush_seen = flush;
    if ((int32_t)(mark - atomic_load(&port->tx.tail)) > 0) {
      atomic_store_explicit(&port->tx.tail, mark, memory_order_release);
    }
  }

  if (c->inflight && accepted) {
    c->tx_bytes += c->out_len;
    c->backlog_ns += c->out_len * char_ns;
    c->inflight = 0;
    c->out_len = 0;
  }

  // Bytes queued before a settings request still go out with the old ones.
  uint32_t n = ring_used(&port->tx);
  uint32_t seq = atomic_load_explicit(&port->cfg_seq, memory_order_acquire);
  int cfg_pending = seq != c->cfg_seen;
  if (cfg_pending) {
    int32_t before = (int32_t)(atomic_load(&port->cfg_mark) - atomic_load(&port->tx.tail));
    if (before < 0) {
      before = 0;
    }
    if (n > (uint32_t)before) {
      n = before;
    }
  }

  if (n > 0) {
    atomic_store(&port->tx_idle, 0);
    if (!c->inflight && accepted) {
      // The terminal accepts a window whether or not its send buffer has room
      // for it, so never give it more than it can hold.
      int64_t room = EL6002_TX_BUFFER - (c->backlog_ns + char_ns - 1) / char_ns;
      if (room > EL6002_DATA_MAX) {
        room = EL6002_DATA_MAX;
      }
      if (n > room) {
        n = room > 0 ? room : 0;
      }
      if (n > 0) {
        ring_get(&port->tx, c->out, n);
        c->out_len = n;
        c->inflight = 1;
        c->cw ^= EL6002_TOGGLE_TX;
      }
    }
    return;
  }

  if (c->inflight || c->backlog_ns > 0) {
    atomic_store(&port->tx_idle, 0);
    return;
  }

  if (cfg_pending) {
    c->cfg_seen = seq;
    c->cfg_error = 0;
    c->target = el6002_cfg_unpack(atomic_load(&port->cfg_want));
    if (el6002_cfg_pack(c->target) != el6002_cfg_pack(c->cur)) {
      el6002_next_setting(c);
    }
    return;
  }
  atomic_store(&port->tx_idle, 1);
}

static void el6002_update_pins(el6002_chan_t *c) {
  const lcec_el6021_baud_t *b = lcec_el6021_baud_by_idx(c->cur.baud);

  if (LCEC_PIN_BIT_GET(c->pin_reset)) {
    c->rx_bytes = c->tx_bytes = 0;
    c->parity_errors = c->framing_errors = c->overrun_errors = c->buffer_full = 0;
  }
  LCEC_PIN_U32_SET(c->pin_state, c->state);
  LCEC_PIN_U32_SET(c->pin_baud, b != NULL ? b->baud : 0);
  LCEC_PIN_U32_SET(c->pin_rx_bytes, c->rx_bytes);
  LCEC_PIN_U32_SET(c->pin_tx_bytes, c->tx_bytes);
  LCEC_PIN_U32_SET(c->pin_parity_errors, c->parity_errors);
  LCEC_PIN_U32_SET(c->pin_framing_errors, c->framing_errors);
  LCEC_PIN_U32_SET(c->pin_overrun_errors, c->overrun_errors);
  LCEC_PIN_U32_SET(c->pin_buffer_full, c->buffer_full);
  LCEC_PIN_BIT_SET(c->pin_cfg_error, c->cfg_error);
  LCEC_PIN_BIT_SET(c->pin_tty_open, atomic_load(&c->port->open_count) > 0);
}

static void lcec_el6002_read(lcec_slave_t *slave, long period) {
  lcec_el6002_data_t *hal_data = (lcec_el6002_data_t *)slave->hal_data;
  uint8_t *pd = lcec_slave_pd(slave);
  (void)period;

  for (int ch = 0; ch < EL6002_CHANS; ch++) {
    el6002_chan_t *c = &hal_data->chans[ch];

    if (!slave->state.operational) {
      c->state = EL6002_DOWN;
      c->last_sw = 0;
    } else {
      c->sw = EC_READ_U16(&pd[c->status_os]);
      uint16_t rising = c->sw & ~c->last_sw;
      c->last_sw = c->sw;
      c->buffer_full += (rising & EL6002_SW_FULL) != 0;
      c->parity_errors += (rising & EL6002_SW_PARITY) != 0;
      c->framing_errors += (rising & EL6002_SW_FRAMING) != 0;
      c->overrun_errors += (rising & EL6002_SW_OVERRUN) != 0;

      if (c->state == EL6002_READY) {
        el6002_receive(c, &pd[c->rx_os]);
      }
    }
    el6002_update_pins(c);
  }
}

static void lcec_el6002_write(lcec_slave_t *slave, long period) {
  lcec_el6002_data_t *hal_data = (lcec_el6002_data_t *)slave->hal_data;
  uint8_t *pd = lcec_slave_pd(slave);

  for (int ch = 0; ch < EL6002_CHANS; ch++) {
    el6002_chan_t *c = &hal_data->chans[ch];

    if (!slave->state.operational) {
      // Do not keep requests for later: a stale command must not reach the
      // device when the bus comes back.
      ring_drop(&c->port->tx);
      atomic_store(&c->port->tx_idle, 1);
      c->state = EL6002_DOWN;
      c->sdo_active = NULL;
      c->inflight = 0;
      c->out_len = 0;
      c->backlog_ns = 0;
      c->cw = 0;
      EC_WRITE_U16(&pd[c->ctrl_os], 0);
      continue;
    }

    c->backlog_ns = c->backlog_ns > period ? c->backlog_ns - period : 0;

    switch (c->state) {
      case EL6002_DOWN:
        // The master has written the startup settings; restore what an
        // application has asked for since.
        if (ecrt_sdo_request_state(c->sdo_baud) == EC_REQUEST_BUSY || ecrt_sdo_request_state(c->sdo_frame) == EC_REQUEST_BUSY ||
            ecrt_sdo_request_state(c->sdo_rtscts) == EC_REQUEST_BUSY) {
          break;
        }
        c->cw = 0;
        c->cur = c->start;
        c->cfg_seen = atomic_load_explicit(&c->port->cfg_seq, memory_order_acquire);
        c->target = el6002_cfg_unpack(atomic_load(&c->port->cfg_want));
        el6002_next_setting(c);
        break;

      case EL6002_SETTINGS:
        el6002_poll_setting(c);
        break;

      case EL6002_INITIALIZE:
        // The terminal clears its buffers and restarts both toggles at 0.
        if (c->init_step == 0) {
          c->cw = EL6002_INIT;
          if (c->sw & EL6002_INIT) {
            c->cw = 0;
            c->init_step = 1;
          }
        } else if (!(c->sw & EL6002_INIT)) {
          c->state = EL6002_READY;
        }
        break;

      case EL6002_READY:
        el6002_send(c);
        break;
    }

    if (c->out_len > 0) {
      memcpy(&pd[c->tx_os], c->out, c->out_len);
    }
    EC_WRITE_U16(&pd[c->ctrl_os], c->cw | ((uint16_t)c->out_len << 8));
  }
}

// ---------------------------------------------------------------------------
// Character device
// ---------------------------------------------------------------------------

#ifdef LCEC_HAVE_CUSE

static int64_t el6002_now(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

/// Put the settings into a termios. The other fields are kept as the
/// application has set them, but have no effect: the port is always raw.
static void el6002_cfg_to_termios(el6002_cfg_t cfg, lcec_el6021_ktermios_t *tio) {
  const lcec_el6021_baud_t *b = lcec_el6021_baud_by_idx(cfg.baud);
  const lcec_el6021_frame_t *f = lcec_el6021_frame_by_idx(cfg.frame);

  tio->c_cflag = b->speed | CREAD | CLOCAL | (f->data_bits == 7 ? CS7 : CS8);
  if (f->parity != 'N') {
    tio->c_cflag |= PARENB | (f->parity == 'O' ? PARODD : 0);
  }
  if (f->stop_bits == 2) {
    tio->c_cflag |= CSTOPB;
  }
  if (cfg.rtscts) {
    tio->c_cflag |= CRTSCTS;
  }
  tio->c_ispeed = b->baud;
  tio->c_ospeed = b->baud;
}

static void el6002_flush_input(el6002_port_t *port) {
  pthread_mutex_lock(&port->lock);
  ring_drop(&port->rx);
  pthread_mutex_unlock(&port->lock);
}

static int el6002_set_termios(el6002_port_t *port, lcec_el6021_ktermios_t *tio) {
  el6002_cfg_t cfg;

  if (lcec_el6021_cflag_to_config(tio->c_cflag, tio->c_ospeed, &cfg.baud, &cfg.frame, &cfg.rtscts) != 0) {
    return -1;
  }
  pthread_mutex_lock(&port->lock);
  port->tio = *tio;
  el6002_cfg_to_termios(cfg, &port->tio);
  pthread_mutex_unlock(&port->lock);

  if (el6002_cfg_pack(cfg) != atomic_load(&port->cfg_want)) {
    atomic_store(&port->cfg_want, el6002_cfg_pack(cfg));
    atomic_store(&port->cfg_mark, atomic_load(&port->tx.head));
    atomic_fetch_add_explicit(&port->cfg_seq, 1, memory_order_release);
  }
  return 0;
}

static void el6002_cuse_open(fuse_req_t req, struct fuse_file_info *fi) {
  el6002_port_t *port = fuse_req_userdata(req);

  if (atomic_load(&port->open_count) == 0) {
    el6002_flush_input(port);
  }
  atomic_fetch_add(&port->open_count, 1);
  fuse_reply_open(req, fi);
}

static void el6002_cuse_release(fuse_req_t req, struct fuse_file_info *fi) {
  el6002_port_t *port = fuse_req_userdata(req);
  (void)fi;
  atomic_fetch_sub(&port->open_count, 1);
  fuse_reply_err(req, 0);
}

/// A signal has interrupted a blocking read: let the notify thread end it.
static void el6002_cuse_interrupt(fuse_req_t req, void *data) {
  el6002_port_t *port = data;

  pthread_mutex_lock(&port->lock);
  for (int i = 0; i < EL6002_MAX_READS; i++) {
    if (port->reads[i].req == req) {
      port->reads[i].interrupted = 1;
    }
  }
  pthread_mutex_unlock(&port->lock);
  el6002_kick(port);
}

static void el6002_cuse_read(fuse_req_t req, size_t size, off_t off, struct fuse_file_info *fi) {
  el6002_port_t *port = fuse_req_userdata(req);
  uint8_t buf[256];
  uint32_t n;
  int slot = -1;
  (void)off;

  if (!(fi->flags & O_NONBLOCK)) {
    // Must be set before the notify thread can see (and free) the request.
    // Interrupts arrive on this thread, so none is missed in between.
    fuse_req_interrupt_func(req, el6002_cuse_interrupt, port);
    if (fuse_req_interrupted(req)) {
      fuse_reply_err(req, EINTR);
      return;
    }
  }

  pthread_mutex_lock(&port->lock);
  n = ring_used(&port->rx);
  if (n > size) n = size;
  if (n > sizeof(buf)) n = sizeof(buf);
  int vmin = port->tio.c_cc[VMIN];
  int vtime = port->tio.c_cc[VTIME];
  if (n > 0) {
    ring_get(&port->rx, buf, n);
  } else if (!(fi->flags & O_NONBLOCK) && (vmin > 0 || vtime > 0)) {
    for (int i = 0; i < EL6002_MAX_READS && slot < 0; i++) {
      if (port->reads[i].req == NULL) {
        slot = i;
        port->reads[i].req = req;
        port->reads[i].size = size;
        port->reads[i].deadline = (vmin == 0) ? el6002_now() + vtime * 100000000LL : 0;
        port->reads[i].interrupted = 0;
      }
    }
  }
  pthread_mutex_unlock(&port->lock);

  if (n > 0) {
    fuse_reply_buf(req, (const char *)buf, n);
  } else if (slot >= 0) {
    el6002_kick(port);  // the notify thread answers; req may be gone already
  } else if (vmin == 0) {
    fuse_reply_buf(req, NULL, 0);
  } else {
    fuse_reply_err(req, EAGAIN);
  }
}

static void el6002_cuse_write(fuse_req_t req, const char *buf, size_t size, off_t off, struct fuse_file_info *fi) {
  el6002_port_t *port = fuse_req_userdata(req);
  (void)off;

  // The queue is much larger than any telegram, so this rarely waits.
  if (!(fi->flags & O_NONBLOCK)) {
    for (int i = 0; i < 2000 && ring_free(&port->tx) == 0 && !atomic_load(&port->stop); i++) {
      usleep(1000);
    }
  }
  uint32_t n = ring_free(&port->tx);
  if (n > size) n = size;
  if (n == 0 && size > 0) {
    fuse_reply_err(req, EAGAIN);
    return;
  }
  ring_put(&port->tx, (const uint8_t *)buf, n);
  fuse_reply_write(req, n);
}

static void el6002_cuse_poll(fuse_req_t req, struct fuse_file_info *fi, struct fuse_pollhandle *ph) {
  el6002_port_t *port = fuse_req_userdata(req);
  struct fuse_pollhandle *old = NULL;
  unsigned revents = 0;
  (void)fi;

  // Register first and look afterwards, so that no wakeup is lost.
  if (ph != NULL) {
    pthread_mutex_lock(&port->lock);
    old = port->ph;
    port->ph = ph;
    port->ph_wants_out = 0;
    pthread_mutex_unlock(&port->lock);
  }
  if (ring_used(&port->rx) > 0) {
    revents |= POLLIN | POLLRDNORM;
  }
  if (ring_free(&port->tx) > 0) {
    revents |= POLLOUT | POLLWRNORM;
  } else {
    pthread_mutex_lock(&port->lock);
    port->ph_wants_out = 1;
    pthread_mutex_unlock(&port->lock);
  }
  fuse_reply_poll(req, revents);

  if (old != NULL) {
    fuse_lowlevel_notify_poll(old);
    fuse_pollhandle_destroy(old);
  }
  if (ph != NULL) {
    el6002_kick(port);
  }
}

/// Answer an ioctl that returns data, asking for the buffer first.
static void el6002_ioctl_out(fuse_req_t req, void *arg, size_t out_bufsz, const void *data, size_t size) {
  if (out_bufsz == 0) {
    struct iovec iov = {.iov_base = arg, .iov_len = size};
    fuse_reply_ioctl_retry(req, NULL, 0, &iov, 1);
  } else {
    fuse_reply_ioctl(req, 0, data, size);
  }
}

static void el6002_cuse_ioctl(fuse_req_t req, int cmd, void *arg, struct fuse_file_info *fi, unsigned int flags, const void *in_buf,
    size_t in_bufsz, size_t out_bufsz) {
  el6002_port_t *port = fuse_req_userdata(req);
  lcec_el6021_ktermios_t tio;
  size_t size;
  int value;
  (void)fi;

  if (flags & FUSE_IOCTL_COMPAT) {
    fuse_reply_err(req, ENOSYS);
    return;
  }

  switch ((unsigned int)cmd) {
    case TCGETS:
    case EL6002_TCGETS2:
      pthread_mutex_lock(&port->lock);
      tio = port->tio;
      pthread_mutex_unlock(&port->lock);
      el6002_ioctl_out(req, arg, out_bufsz, &tio, cmd == TCGETS ? LCEC_EL6021_KTERMIOS_SIZE : LCEC_EL6021_KTERMIOS2_SIZE);
      return;

    case TCSETS:
    case TCSETSW:
    case TCSETSF:
    case EL6002_TCSETS2:
    case EL6002_TCSETSW2:
    case EL6002_TCSETSF2:
      size = (cmd == TCSETS || cmd == TCSETSW || cmd == TCSETSF) ? LCEC_EL6021_KTERMIOS_SIZE : LCEC_EL6021_KTERMIOS2_SIZE;
      if (in_bufsz == 0) {
        struct iovec iov = {.iov_base = arg, .iov_len = size};
        fuse_reply_ioctl_retry(req, &iov, 1, NULL, 0);
        return;
      }
      memset(&tio, 0, sizeof(tio));
      memcpy(&tio, in_buf, in_bufsz < size ? in_bufsz : size);
      if (el6002_set_termios(port, &tio) != 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "%s: unsupported serial settings requested\n", port->tty_name);
        fuse_reply_err(req, EINVAL);
        return;
      }
      if (cmd == TCSETSF || (unsigned int)cmd == EL6002_TCSETSF2) {
        el6002_flush_input(port);
      }
      fuse_reply_ioctl(req, 0, NULL, 0);
      return;

    case TCFLSH:  // the argument is passed by value
      if ((long)arg == TCIFLUSH || (long)arg == TCIOFLUSH) {
        el6002_flush_input(port);
      }
      if ((long)arg == TCOFLUSH || (long)arg == TCIOFLUSH) {
        atomic_store(&port->flush_mark, atomic_load(&port->tx.head));
        atomic_fetch_add_explicit(&port->flush_seq, 1, memory_order_release);
      }
      fuse_reply_ioctl(req, 0, NULL, 0);
      return;

    case TCSBRK:  // tcdrain() is TCSBRK with a non-zero argument
      if ((long)arg != 0) {
        for (int i = 0; i < 2000 && !atomic_load(&port->stop) && (ring_used(&port->tx) > 0 || !atomic_load(&port->tx_idle)); i++) {
          usleep(1000);
        }
      }
      fuse_reply_ioctl(req, 0, NULL, 0);
      return;

    case FIONREAD:
      value = ring_used(&port->rx);
      el6002_ioctl_out(req, arg, out_bufsz, &value, sizeof(value));
      return;

    case TIOCOUTQ:
      value = ring_used(&port->tx);
      el6002_ioctl_out(req, arg, out_bufsz, &value, sizeof(value));
      return;

    case TIOCMGET:
      value = TIOCM_DTR | TIOCM_RTS | TIOCM_CTS | TIOCM_DSR | TIOCM_CD;
      el6002_ioctl_out(req, arg, out_bufsz, &value, sizeof(value));
      return;

    // accepted without effect: the terminal has no lines or functions for them
    case TIOCMSET:
    case TIOCMBIS:
    case TIOCMBIC:
    case TIOCSBRK:
    case TIOCCBRK:
    case TCSBRKP:
    case TCXONC:
    case TIOCEXCL:
    case TIOCNXCL:
      fuse_reply_ioctl(req, 0, NULL, 0);
      return;

    default:
      fuse_reply_err(req, ENOTTY);
      return;
  }
}

static const struct cuse_lowlevel_ops el6002_cuse_ops = {
    .open = el6002_cuse_open,
    .read = el6002_cuse_read,
    .write = el6002_cuse_write,
    .release = el6002_cuse_release,
    .ioctl = el6002_cuse_ioctl,
    .poll = el6002_cuse_poll,
};

/// Complete the blocking reads that have data, timed out or were interrupted.
static void el6002_serve_reads(el6002_port_t *port) {
  for (int i = 0; i < EL6002_MAX_READS; i++) {
    el6002_pending_read_t *r = &port->reads[i];
    fuse_req_t req = NULL;
    uint8_t buf[256];
    uint32_t n = 0;
    int err = 0;

    pthread_mutex_lock(&port->lock);
    if (r->req != NULL) {
      if (atomic_load(&port->stop)) {
        req = r->req;
        err = EIO;
      } else if (r->interrupted) {
        req = r->req;
        err = EINTR;
      } else if ((n = ring_used(&port->rx)) > 0) {
        req = r->req;
        if (n > r->size) n = r->size;
        if (n > sizeof(buf)) n = sizeof(buf);
        ring_get(&port->rx, buf, n);
      } else if (r->deadline != 0 && el6002_now() >= r->deadline) {
        req = r->req;
      }
      if (req != NULL) {
        r->req = NULL;
      }
    }
    pthread_mutex_unlock(&port->lock);

    if (req != NULL && err != 0) {
      fuse_reply_err(req, err);
    } else if (req != NULL) {
      fuse_reply_buf(req, (const char *)buf, n);
    }
  }
}

static void el6002_serve_poll(el6002_port_t *port) {
  struct fuse_pollhandle *ph = NULL;

  pthread_mutex_lock(&port->lock);
  if (port->ph != NULL &&
      (atomic_load(&port->stop) || ring_used(&port->rx) > 0 || (port->ph_wants_out && ring_free(&port->tx) > 0))) {
    ph = port->ph;
    port->ph = NULL;
  }
  pthread_mutex_unlock(&port->lock);

  if (ph != NULL) {
    fuse_lowlevel_notify_poll(ph);
    fuse_pollhandle_destroy(ph);
  }
}

/// How long the notify thread may sleep without being kicked, in ms.
static int el6002_notify_timeout(el6002_port_t *port) {
  int64_t next = 0;
  int timeout = -1;

  pthread_mutex_lock(&port->lock);
  for (int i = 0; i < EL6002_MAX_READS; i++) {
    if (port->reads[i].req != NULL && port->reads[i].deadline != 0 && (next == 0 || port->reads[i].deadline < next)) {
      next = port->reads[i].deadline;
    }
  }
  if (next != 0) {
    int64_t left = next - el6002_now();
    timeout = left > 0 ? left / 1000000 + 1 : 0;
  }
  if (port->ph != NULL && port->ph_wants_out && (timeout < 0 || timeout > 5)) {
    timeout = 5;  // the realtime thread does not signal room in the queue
  }
  pthread_mutex_unlock(&port->lock);
  return timeout;
}

static void *el6002_notify_main(void *arg) {
  el6002_port_t *port = arg;

  while (!atomic_load(&port->stop)) {
    struct pollfd pfd = {.fd = port->efd, .events = POLLIN};
    if (poll(&pfd, 1, el6002_notify_timeout(port)) > 0) {
      uint64_t count;
      ssize_t unused = read(port->efd, &count, sizeof(count));
      (void)unused;
    }
    el6002_serve_reads(port);
    el6002_serve_poll(port);
  }
  // let go of everybody who still waits
  el6002_serve_reads(port);
  el6002_serve_poll(port);
  return NULL;
}

static ssize_t el6002_io_writev(int fd, struct iovec *iov, int count, void *userdata) {
  (void)userdata;
  return writev(fd, iov, count);
}

/// Wait for a request or for the stop event: fuse_session_exit() alone does
/// not wake up a read from /dev/cuse.
static ssize_t el6002_io_read(int fd, void *buf, size_t len, void *userdata) {
  el6002_port_t *port = userdata;
  struct pollfd pfd[2] = {{.fd = fd, .events = POLLIN}, {.fd = port->stop_efd, .events = POLLIN}};

  while (poll(pfd, 2, -1) < 0) {
    if (errno != EINTR) {
      return -1;
    }
  }
  if (pfd[1].revents) {
    errno = EINTR;
    return -1;
  }
  return read(fd, buf, len);
}

static const struct fuse_custom_io el6002_cuse_io = {
    .writev = el6002_io_writev,
    .read = el6002_io_read,
};

static void *el6002_session_main(void *arg) {
  el6002_port_t *port = arg;
  fuse_session_loop(port->se);
  return NULL;
}

/// Start a normal (non-realtime) thread that does not take signals.
static int el6002_thread_start(pthread_t *thread, void *(*fn)(void *), el6002_port_t *port) {
  struct sched_param param = {.sched_priority = 0};
  pthread_attr_t attr;
  sigset_t all, old;
  int err;

  pthread_attr_init(&attr);
  pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
  pthread_attr_setschedpolicy(&attr, SCHED_OTHER);
  pthread_attr_setschedparam(&attr, &param);
  sigfillset(&all);
  pthread_sigmask(SIG_SETMASK, &all, &old);
  err = pthread_create(thread, &attr, fn, port);
  pthread_sigmask(SIG_SETMASK, &old, NULL);
  pthread_attr_destroy(&attr);
  return err;
}

static int el6002_tty_start(el6002_port_t *port) {
  char devname[EL6002_NAME_LEN + 16];
  const char *dev_info[1] = {devname};
  struct cuse_info ci = {.dev_info_argc = 1, .dev_info_argv = dev_info, .flags = CUSE_UNRESTRICTED_IOCTL};
  char progname[] = "lcec-el6002";
  char *argv[1] = {progname};
  int fd, err;

  // raw port, blocking read returns with the first byte
  memset(&port->tio, 0, sizeof(port->tio));
  port->tio.c_cc[VMIN] = 1;
  el6002_cfg_to_termios(el6002_cfg_unpack(atomic_load(&port->cfg_want)), &port->tio);

  // rtapi_app is setuid root but accesses files as the user
  uid_t user = setfsuid(0);
  fd = open("/dev/cuse", O_RDWR | O_CLOEXEC);
  err = errno;
  setfsuid(user);
  if (fd < 0) {
    rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "%s: cannot open /dev/cuse: %s (modprobe cuse?)\n", port->tty_name, strerror(err));
    return -1;
  }

  snprintf(devname, sizeof(devname), "DEVNAME=%s", port->tty_name);
  port->args = (struct fuse_args)FUSE_ARGS_INIT(1, argv);
  port->se = cuse_lowlevel_new(&port->args, &ci, &el6002_cuse_ops, port);
  if (port->se == NULL) {
    rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "%s: failed to create CUSE session\n", port->tty_name);
    close(fd);
    fuse_opt_free_args(&port->args);
    return -1;
  }
  if (fuse_session_custom_io(port->se, &el6002_cuse_io, fd) != 0) {
    rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "%s: failed to set up CUSE session\n", port->tty_name);
    close(fd);
    goto fail_session;
  }

  pthread_mutex_init(&port->lock, NULL);
  port->efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  port->stop_efd = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (port->efd < 0 || port->stop_efd < 0) {
    rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "%s: eventfd: %s\n", port->tty_name, strerror(errno));
    goto fail_fds;
  }
  if (el6002_thread_start(&port->notify_thread, el6002_notify_main, port) != 0) {
    rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "%s: failed to start thread\n", port->tty_name);
    goto fail_fds;
  }
  if (el6002_thread_start(&port->session_thread, el6002_session_main, port) != 0) {
    rtapi_print_msg(RTAPI_MSG_ERR, LCEC_MSG_PFX "%s: failed to start thread\n", port->tty_name);
    atomic_store(&port->stop, 1);
    el6002_kick(port);
    pthread_join(port->notify_thread, NULL);
    goto fail_fds;
  }

  port->running = 1;
  rtapi_print_msg(RTAPI_MSG_INFO, LCEC_MSG_PFX "serial port /dev/%s\n", port->tty_name);
  return 0;

fail_fds:
  if (port->efd >= 0) close(port->efd);
  if (port->stop_efd >= 0) close(port->stop_efd);
  port->efd = -1;
  pthread_mutex_destroy(&port->lock);
fail_session:
  fuse_session_destroy(port->se);
  fuse_opt_free_args(&port->args);
  port->se = NULL;
  return -1;
}

static void el6002_tty_stop(el6002_port_t *port) {
  uint64_t one = 1;
  ssize_t unused;

  if (!port->running) {
    return;
  }
  port->running = 0;
  atomic_store(&port->stop, 1);
  fuse_session_exit(port->se);
  unused = write(port->stop_efd, &one, sizeof(one));
  (void)unused;
  pthread_join(port->session_thread, NULL);
  // no new requests now: the notify thread answers what is left
  el6002_kick(port);
  pthread_join(port->notify_thread, NULL);

  fuse_session_destroy(port->se);
  fuse_opt_free_args(&port->args);
  close(port->efd);
  close(port->stop_efd);
  port->efd = -1;
  pthread_mutex_destroy(&port->lock);
}

#endif  // LCEC_HAVE_CUSE