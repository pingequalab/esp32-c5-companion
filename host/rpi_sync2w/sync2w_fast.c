// SPDX-License-Identifier: MIT
/*
 * sync2w_fast.c — Single-file zero-dependency C accelerator backend for SYNC-2W v2.
 *
 * Bridges ESP32-C5 Companion over Raspberry Pi / CardputerZero top-header GPIO
 * (/dev/gpiomem: BCM7 -> C5 GPIO6 CLK/PWM, BCM22 <- C5 GPIO7 FSPIQ MISO) to a
 * POSIX PTY symlink (default: /run/ttySCOUT0), targeting 20-30 KB/s at <3% CPU.
 *
 * SYNC-2W v2 preemption immunity:
 *   - Protocol version 2 header guard (rejects mismatched firmware/bridge versions)
 *   - Dual-pulse ACK_DATA (2x 160..340 us, 15..250 us LOW gap) for data frames
 *   - 3-pulse EXIT_TO_UART (3x >=3000 us, 40..2000 us LOW gaps)
 *   - Lossless in-session RESYNC on single >=3000 us Linux scheduling preemptions
 *   - Relaxed downlink PWM windows (bit 0: 2..22 us, bit 1: 26..115 us)
 *
 * Build standalone binary (Linux & macOS, pure POSIX libc, no external libs):
 *   cc -O2 -Wall -Wextra -Werror sync2w_fast.c -o sync2w_fast
 *
 * Build shared library for cross-language unittest verification:
 *   cc -O2 -Wall -Wextra -Werror -DSYNC2W_SHARED_LIB -shared -fPIC sync2w_fast.c -o libsync2w_fast.so
 */

#if defined(__APPLE__)
#define _DARWIN_C_SOURCE
#else
#define _GNU_SOURCE
#define _XOPEN_SOURCE 700
#endif

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

/* -------------------------------------------------------------------------
 * SYNC-2W v2 wire constants (exact match with src/core/c5c_board_config.h)
 * ------------------------------------------------------------------------- */
#define SYNC2W_PROTO_VER             2u
#define SYNC2W_UPLINK_MAGIC          0xA5u
#define SYNC2W_EMPTY_MAGIC           0x00u
#define SYNC2W_DOWNLINK_MAGIC        0x5Au
#define SYNC2W_FRAME_BYTES           64u
#define SYNC2W_MAX_TX_PAYLOAD        57u
#define SYNC2W_MAX_DL_PAYLOAD        64u
#define SYNC2W_MAX_DL_FRAME_BYTES    69u

#define SYNC2W_FLAG_MORE_TX          0x01u
#define SYNC2W_FLAG_RX_FULL          0x02u
#define SYNC2W_FLAG_DL_ERR           0x04u
#define SYNC2W_FLAG_DL_DUP           0x08u

#define SYNC2W_ACK_TARGET_US         210u
#define SYNC2W_ACK_SAFE_MIN          165u
#define SYNC2W_ACK_SAFE_MAX          330u
#define SYNC2W_ACK_DATA_GAP_US       60u
#define SYNC2W_ACK_GAP_SAFE_MIN      20u
#define SYNC2W_ACK_GAP_SAFE_MAX      235u
#define SYNC2W_ENTER_DL_TARGET_US    550u
#define SYNC2W_NAK_TARGET_US         1150u
#define SYNC2W_EXIT_PULSE_COUNT      3u
#define SYNC2W_EXIT_TARGET_US        4500u
#define SYNC2W_EXIT_GAP_US           200u
#define SYNC2W_DL_BIT0_TARGET_US     7u
#define SYNC2W_DL_BIT1_TARGET_US     38u
#define SYNC2W_COMMIT_TARGET_US      210u

#define SYNC2W_DL_BIT0_SAFE_MIN      3u
#define SYNC2W_DL_BIT0_SAFE_MAX      20u
#define SYNC2W_DL_BIT1_SAFE_MIN      28u
#define SYNC2W_DL_BIT1_SAFE_MAX      110u
#define SYNC2W_DL_EXITED_SUSPECT_US  145u
#define SYNC2W_DL_TX_CHUNK           12u
#define SYNC2W_PREEMPT_CLK_WARN      95u
#define SYNC2W_PREEMPT_RESYNC_US     2800u
#define SYNC2W_RESYNC_GUARD_LOW_US   2500u
#define SYNC2W_MAX_BAD_FRAMES        24u
#define SYNC2W_MAX_RX_FULL_WAITS     250u
#define TX_PENDING_CAP               16384u

/* BCM2835 / BCM2837 / BCM2710 / BCM2711 /dev/gpiomem word offsets */
#define GPIOMEM_MAP_BYTES          4096u
#define REG_GPFSEL0                (0x00u / 4u)
#define REG_GPSET0                 (0x1Cu / 4u)
#define REG_GPCLR0                 (0x28u / 4u)
#define REG_GPLEV0                 (0x34u / 4u)

#define DEFAULT_CLK_PIN            7
#define DEFAULT_MISO_PIN           22
#define PROTECTED_RST_PIN          23 /* C-01 hard rule: EXT #3 ALWAYS INPUT */
#define GNSS_TX_PIN                14
#define GNSS_RX_PIN                15

#define RX_RING_CAP                65536u /* power of two */

typedef struct {
  uint8_t magic;
  uint8_t version;
  uint8_t flags;
  uint8_t tx_seq;
  uint8_t rx_ack_seq;
  uint8_t payload_len;
  uint8_t is_empty_fast;
  uint8_t crc_ok;
} Sync2wUplinkMetaC;

typedef struct {
  const char* dev_dir;
  const char* dt_root;
  const char* proc_modules;
  const char* rfu_driver_dir;
  const char* ext_usb_gpio_fun;
  const char* ext_5v_out;
} Sync2wGuardPaths;

typedef struct {
  int rfu_conflict;
  int ext_usb_present;
  int ext_usb_val; /* -1 if unreadable/corrupt */
  int ext_5v_val;  /* -1 if file absent */
  char reason[512];
} Sync2wGuardResult;

typedef struct {
  uint64_t rx_bytes;
  uint64_t tx_bytes;
  uint64_t uplink_data_frames;
  uint64_t uplink_ack_frames;
  uint64_t uplink_empty_fast;
  uint64_t uplink_crc_retries;
  uint64_t uplink_dup_frames;
  uint64_t downlink_frames_ok;
  uint64_t downlink_restarts;
  uint64_t downlink_retries;
  uint64_t preempt_recoveries;
  uint64_t handshakes;
} Sync2wStats;

/* -------------------------------------------------------------------------
 * Pure wire codec (exported for C + ctypes cross-verification)
 * ------------------------------------------------------------------------- */
uint16_t sync2w_crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFu;
  if (!data) {
    return crc;
  }
  for (size_t i = 0; i < len; ++i) {
    uint8_t x = (uint8_t)((crc >> 8u) ^ data[i]);
    x ^= (uint8_t)(x >> 4u);
    crc = (uint16_t)((crc << 8u) ^
                     ((uint16_t)x << 12u) ^
                     ((uint16_t)x << 5u) ^
                     (uint16_t)x);
  }
  return crc;
}

size_t sync2w_encode_downlink(uint8_t dl_seq,
                              const uint8_t* payload,
                              size_t len,
                              uint8_t* out_buf,
                              size_t out_cap) {
  if (!out_buf || len > SYNC2W_MAX_DL_PAYLOAD) {
    return 0;
  }
  if (len > 0 && !payload) {
    return 0;
  }
  const size_t total = 3u + len + 2u;
  if (out_cap < total) {
    return 0;
  }
  out_buf[0] = SYNC2W_DOWNLINK_MAGIC;
  out_buf[1] = dl_seq;
  out_buf[2] = (uint8_t)len;
  if (len > 0) {
    memcpy(out_buf + 3, payload, len);
  }
  const uint16_t crc = sync2w_crc16_ccitt(out_buf, 3u + len);
  out_buf[3u + len] = (uint8_t)((crc >> 8u) & 0xFFu);
  out_buf[4u + len] = (uint8_t)(crc & 0xFFu);
  return total;
}

int sync2w_decode_uplink(const uint8_t frame[SYNC2W_FRAME_BYTES],
                         Sync2wUplinkMetaC* out_meta) {
  if (!frame || !out_meta) {
    return 0;
  }
  memset(out_meta, 0, sizeof(*out_meta));
  out_meta->magic = frame[0];
  if (frame[0] == SYNC2W_EMPTY_MAGIC) {
    out_meta->is_empty_fast = 1u;
    out_meta->crc_ok = 1u;
    return 1;
  }
  if (frame[0] != SYNC2W_UPLINK_MAGIC) {
    return 0;
  }
  out_meta->version = (uint8_t)((frame[1] >> 4u) & 0x0Fu);
  out_meta->flags = (uint8_t)(frame[1] & 0x0Fu);
  out_meta->tx_seq = frame[2];
  out_meta->rx_ack_seq = frame[3];
  out_meta->payload_len = frame[4];

  if (out_meta->version != SYNC2W_PROTO_VER ||
      out_meta->payload_len > SYNC2W_MAX_TX_PAYLOAD) {
    return 0;
  }
  const uint16_t expected = sync2w_crc16_ccitt(frame, SYNC2W_FRAME_BYTES - 2u);
  const uint16_t got = (uint16_t)(((uint16_t)frame[SYNC2W_FRAME_BYTES - 2u] << 8u) |
                                  (uint16_t)frame[SYNC2W_FRAME_BYTES - 1u]);
  if (got == expected) {
    out_meta->crc_ok = 1u;
    return 1;
  }
  return 0;
}

/* -------------------------------------------------------------------------
 * Hardware & OS safety guards
 * ------------------------------------------------------------------------- */
int sync2w_validate_pins(int clk_pin,
                         int miso_pin,
                         int allow_gnss_pins,
                         char* err_buf,
                         size_t err_cap) {
  const int pins[2] = {clk_pin, miso_pin};
  const char* names[2] = {"clk_pin", "miso_pin"};
  for (int i = 0; i < 2; ++i) {
    if (pins[i] < 0 || pins[i] > 27) {
      if (err_buf && err_cap > 0) {
        snprintf(err_buf, err_cap, "%s=%d out of range 0..27", names[i], pins[i]);
      }
      return -1;
    }
    if (pins[i] == PROTECTED_RST_PIN) {
      if (err_buf && err_cap > 0) {
        snprintf(err_buf, err_cap,
                 "C-01 violation: %s=BCM23 (EXT #3) is permanently INPUT-only",
                 names[i]);
      }
      return -2;
    }
    if (!allow_gnss_pins && (pins[i] == GNSS_TX_PIN || pins[i] == GNSS_RX_PIN)) {
      if (err_buf && err_cap > 0) {
        snprintf(err_buf, err_cap,
                 "%s=BCM%d collides with CardputerZero GNSS UART (/dev/serial0)",
                 names[i], pins[i]);
      }
      return -3;
    }
  }
  if (clk_pin == miso_pin) {
    if (err_buf && err_cap > 0) {
      snprintf(err_buf, err_cap, "clk_pin and miso_pin must differ (both BCM%d)", clk_pin);
    }
    return -4;
  }
  return 0;
}

static int read_small_text_file(const char* path, char* buf, size_t cap) {
  if (!path || !buf || cap == 0) {
    return -1;
  }
  int fd = open(path, O_RDONLY);
  if (fd < 0) {
    return -1;
  }
  ssize_t n = read(fd, buf, cap - 1u);
  close(fd);
  if (n < 0) {
    return -1;
  }
  for (ssize_t i = 0; i < n; ++i) {
    if (buf[i] == '\0') {
      buf[i] = ' ';
    }
  }
  buf[n] = '\0';
  return (int)n;
}

static bool contains_ci(const char* hay, const char* needle) {
  if (!hay || !needle || !*needle) {
    return false;
  }
  const size_t nlen = strlen(needle);
  for (const char* p = hay; *p; ++p) {
    size_t k = 0;
    while (k < nlen && p[k]) {
      char a = p[k];
      char b = needle[k];
      if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
      if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
      if (a != b) break;
      ++k;
    }
    if (k == nlen) {
      return true;
    }
  }
  return false;
}

static int scan_dt_tree_for_rfu(const char* dir_path, int depth, char* hit_buf, size_t hit_cap) {
  if (!dir_path || depth > 8) {
    return 0;
  }
  DIR* d = opendir(dir_path);
  if (!d) {
    return 0;
  }
  int found = 0;
  struct dirent* ent = NULL;
  while ((ent = readdir(d)) != NULL) {
    if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
      continue;
    }
    char child[PATH_MAX];
    int cn = snprintf(child, sizeof(child), "%s/%s", dir_path, ent->d_name);
    if (cn <= 0 || (size_t)cn >= sizeof(child)) {
      continue;
    }
    struct stat st;
    if (lstat(child, &st) != 0) {
      continue;
    }
    if (!S_ISDIR(st.st_mode)) {
      continue;
    }

    bool matched = contains_ci(ent->d_name, "rpi-fw-uart") ||
                   contains_ci(ent->d_name, "fw-uart") ||
                   contains_ci(ent->d_name, "fw_uart");
    if (!matched) {
      char compat_path[PATH_MAX];
      char compat_txt[256];
      int pn = snprintf(compat_path, sizeof(compat_path), "%s/compatible", child);
      if (pn > 0 && (size_t)pn < sizeof(compat_path) &&
          read_small_text_file(compat_path, compat_txt, sizeof(compat_txt)) > 0) {
        if (contains_ci(compat_txt, "rpi-fw-uart") ||
            contains_ci(compat_txt, "firmware-uart")) {
          matched = true;
        }
      }
    }
    if (matched) {
      char status_path[PATH_MAX];
      char status_txt[64];
      bool disabled = false;
      int sn = snprintf(status_path, sizeof(status_path), "%s/status", child);
      if (sn > 0 && (size_t)sn < sizeof(status_path) &&
          read_small_text_file(status_path, status_txt, sizeof(status_txt)) > 0) {
        if (contains_ci(status_txt, "disabled")) {
          disabled = true;
        }
      }
      if (!disabled) {
        found = 1;
        if (hit_buf && hit_cap > 0) {
          int max_len = (hit_cap > 4u) ? (int)(hit_cap - 4u) : 0;
          snprintf(hit_buf, hit_cap, "dt:%.*s", max_len, child);
        }
        break;
      }
    }
    if (scan_dt_tree_for_rfu(child, depth + 1, hit_buf, hit_cap)) {
      found = 1;
      break;
    }
  }
  closedir(d);
  return found;
}

static void scan_guards_internal(const Sync2wGuardPaths* paths, Sync2wGuardResult* res) {
  memset(res, 0, sizeof(*res));
  res->ext_usb_val = -1;
  res->ext_5v_val = -1;

  /* 1. /dev/ttyRFU* */
  if (paths->dev_dir) {
    DIR* d = opendir(paths->dev_dir);
    if (d) {
      struct dirent* ent = NULL;
      while ((ent = readdir(d)) != NULL) {
        if (strncmp(ent->d_name, "ttyRFU", 6) == 0) {
          res->rfu_conflict = 1;
          snprintf(res->reason, sizeof(res->reason), "dev:%s/%s",
                   paths->dev_dir, ent->d_name);
          break;
        }
      }
      closedir(d);
    }
  }

  /* 2. /proc/device-tree */
  if (!res->rfu_conflict && paths->dt_root) {
    if (scan_dt_tree_for_rfu(paths->dt_root, 0, res->reason, sizeof(res->reason))) {
      res->rfu_conflict = 1;
    }
  }

  /* 3. /proc/modules */
  if (!res->rfu_conflict && paths->proc_modules) {
    FILE* fp = fopen(paths->proc_modules, "r");
    if (fp) {
      char line[256];
      while (fgets(line, sizeof(line), fp)) {
        if (strncmp(line, "rpi_fw_uart ", 12) == 0 ||
            strncmp(line, "rpi-fw-uart ", 12) == 0 ||
            strcmp(line, "rpi_fw_uart\n") == 0) {
          res->rfu_conflict = 1;
          snprintf(res->reason, sizeof(res->reason), "module:rpi_fw_uart");
          break;
        }
      }
      fclose(fp);
    }
  }

  /* 4. /sys/bus/platform/drivers/rpi-fw-uart bound devices (symlinks/dirs only) */
  if (!res->rfu_conflict && paths->rfu_driver_dir) {
    DIR* d = opendir(paths->rfu_driver_dir);
    if (d) {
      struct dirent* ent = NULL;
      while ((ent = readdir(d)) != NULL) {
        if (ent->d_name[0] == '.' ||
            strcmp(ent->d_name, "bind") == 0 ||
            strcmp(ent->d_name, "unbind") == 0 ||
            strcmp(ent->d_name, "uevent") == 0 ||
            strcmp(ent->d_name, "module") == 0) {
          continue;
        }
        char entry_path[PATH_MAX];
        int en = snprintf(entry_path, sizeof(entry_path), "%s/%s",
                          paths->rfu_driver_dir, ent->d_name);
        struct stat st;
        if (en <= 0 || (size_t)en >= sizeof(entry_path) || lstat(entry_path, &st) != 0) {
          continue;
        }
        if (!S_ISLNK(st.st_mode) && !S_ISDIR(st.st_mode)) {
          continue;
        }
        res->rfu_conflict = 1;
        snprintf(res->reason, sizeof(res->reason), "driver:%s", ent->d_name);
        break;
      }
      closedir(d);
    }
  }

  /* 5. CardputerZero ext_usb_gpio_fun (fail-closed if path exists but unreadable/non-integer) */
  char num_buf[32];
  if (paths->ext_usb_gpio_fun) {
    struct stat est;
    if (lstat(paths->ext_usb_gpio_fun, &est) == 0) {
      res->ext_usb_present = 1;
      if (read_small_text_file(paths->ext_usb_gpio_fun, num_buf, sizeof(num_buf)) > 0) {
        char* endp = NULL;
        errno = 0;
        long v = strtol(num_buf, &endp, 10);
        if (errno == 0 && endp && endp != num_buf) {
          while (*endp == ' ' || *endp == '\n' || *endp == '\r' || *endp == '\t') {
            ++endp;
          }
          if (*endp == '\0' && v >= 0 && v <= 1024) {
            res->ext_usb_val = (int)v;
          }
        }
      }
    }
  }

  /* 6. Informational ext_5v_out */
  if (paths->ext_5v_out &&
      read_small_text_file(paths->ext_5v_out, num_buf, sizeof(num_buf)) > 0) {
    char* endp = NULL;
    long v = strtol(num_buf, &endp, 10);
    if (endp != num_buf) {
      res->ext_5v_val = (int)v;
    }
  }
}

static void attempt_unload_rfu_c(const Sync2wGuardPaths* paths) {
  /* Unbind platform driver devices if present */
  if (paths->rfu_driver_dir) {
    char unbind_path[PATH_MAX];
    int un = snprintf(unbind_path, sizeof(unbind_path), "%s/unbind", paths->rfu_driver_dir);
    if (un > 0 && (size_t)un < sizeof(unbind_path)) {
      DIR* d = opendir(paths->rfu_driver_dir);
      if (d) {
        struct dirent* ent = NULL;
        while ((ent = readdir(d)) != NULL) {
          if (ent->d_name[0] == '.' ||
              strcmp(ent->d_name, "bind") == 0 ||
              strcmp(ent->d_name, "unbind") == 0 ||
              strcmp(ent->d_name, "uevent") == 0 ||
              strcmp(ent->d_name, "module") == 0) {
            continue;
          }
          char entry_path[PATH_MAX];
          int en = snprintf(entry_path, sizeof(entry_path), "%s/%s",
                            paths->rfu_driver_dir, ent->d_name);
          struct stat st;
          if (en <= 0 || (size_t)en >= sizeof(entry_path) || lstat(entry_path, &st) != 0) {
            continue;
          }
          if (!S_ISLNK(st.st_mode) && !S_ISDIR(st.st_mode)) {
            continue;
          }
          int fd = open(unbind_path, O_WRONLY);
          if (fd >= 0) {
            ssize_t wr = write(fd, ent->d_name, strlen(ent->d_name));
            (void)wr;
            close(fd);
          }
        }
        closedir(d);
      }
    }
  }

  /* Best-effort rmmod rpi_fw_uart without invoking shell */
  pid_t pid = fork();
  if (pid == 0) {
    int null_fd = open("/dev/null", O_RDWR);
    if (null_fd >= 0) {
      dup2(null_fd, STDOUT_FILENO);
      dup2(null_fd, STDERR_FILENO);
      close(null_fd);
    }
    char* const argv[] = {"rmmod", "rpi_fw_uart", NULL};
    execvp("rmmod", argv);
    _exit(127);
  } else if (pid > 0) {
    int status = 0;
    (void)waitpid(pid, &status, 0);
  }
}

int sync2w_check_guards(int clk_pin,
                        int miso_pin,
                        int unload_rfu,
                        int enforce_ext_usb_zero,
                        int allow_gnss_pins,
                        const Sync2wGuardPaths* custom_paths,
                        char* err_buf,
                        size_t err_cap) {
  int pin_rc = sync2w_validate_pins(clk_pin, miso_pin, allow_gnss_pins, err_buf, err_cap);
  if (pin_rc != 0) {
    return pin_rc;
  }

  Sync2wGuardPaths defaults = {
      "/dev",
      "/proc/device-tree",
      "/proc/modules",
      "/sys/bus/platform/drivers/rpi-fw-uart",
      "/sys/class/leds/ext_usb_gpio_fun/brightness",
      "/sys/class/leds/ext_5v_out/brightness",
  };
  const Sync2wGuardPaths* p = custom_paths ? custom_paths : &defaults;

  Sync2wGuardResult res;
  scan_guards_internal(p, &res);

  if (res.rfu_conflict) {
    if (!unload_rfu) {
      if (err_buf && err_cap > 0) {
        snprintf(err_buf, err_cap,
                 "BLOCKED: rpi-fw-uart (/dev/ttyRFU0) conflict (%s). "
                 "Use --unload-rfu or disable dtoverlay=rpi-fw-uart and reboot.",
                 res.reason);
      }
      return -10;
    }
    attempt_unload_rfu_c(p);
    scan_guards_internal(p, &res);
    if (res.rfu_conflict) {
      if (err_buf && err_cap > 0) {
        snprintf(err_buf, err_cap,
                 "BLOCKED: --unload-rfu did not clear VPU rpi-fw-uart (%s). "
                 "Remove dtoverlay=rpi-fw-uart from /boot/firmware/config.txt and reboot.",
                 res.reason);
      }
      return -11;
    }
  }

  if (res.ext_usb_present && res.ext_usb_val != 0) {
    if (enforce_ext_usb_zero && p->ext_usb_gpio_fun) {
      int fd = open(p->ext_usb_gpio_fun, O_WRONLY);
      if (fd >= 0) {
        ssize_t wr = write(fd, "0\n", 2);
        (void)wr;
        close(fd);
      }
      scan_guards_internal(p, &res);
    }
    if (res.ext_usb_val != 0) {
      if (err_buf && err_cap > 0) {
        if (res.ext_usb_val < 0) {
          snprintf(err_buf, err_cap,
                   "BLOCKED (C-01): ext_usb_gpio_fun exists but is unreadable/invalid "
                   "(must be verified 0)");
        } else {
          snprintf(err_buf, err_cap,
                   "BLOCKED (C-01): ext_usb_gpio_fun=%d "
                   "(must be 0 so USB4 D- does not drive EXT #3)",
                   res.ext_usb_val);
        }
      }
      return -12;
    }
  }

  return 0;
}

/* Pure buffer helper exported for unit testing BCM23=INPUT enforcement */
int sync2w_gpiomem_setup_buffer(volatile uint32_t* regs,
                                int clk_pin,
                                int miso_pin,
                                int* out_bcm23_corrected) {
  if (!regs) {
    return -1;
  }
  if (sync2w_validate_pins(clk_pin, miso_pin, 1, NULL, 0) != 0) {
    return -2;
  }
  if (out_bcm23_corrected) {
    *out_bcm23_corrected = 0;
  }

  /* C-01 hard guard: BCM23 (EXT #3) MUST stay INPUT (0b000) */
  const uint32_t rst_reg = REG_GPFSEL0 + (uint32_t)(PROTECTED_RST_PIN / 10);
  const uint32_t rst_shift = (uint32_t)((PROTECTED_RST_PIN % 10) * 3);
  uint32_t rst_val = regs[rst_reg];
  if (((rst_val >> rst_shift) & 7u) != 0u) {
    regs[rst_reg] = rst_val & ~(7u << rst_shift);
    if (out_bcm23_corrected) {
      *out_bcm23_corrected = 1;
    }
  }

  /* MISO = INPUT (0b000) */
  const uint32_t miso_reg = REG_GPFSEL0 + (uint32_t)(miso_pin / 10);
  const uint32_t miso_shift = (uint32_t)((miso_pin % 10) * 3);
  regs[miso_reg] = regs[miso_reg] & ~(7u << miso_shift);

  /* Pre-drive CLK HIGH (UART1 idle) then configure CLK = OUTPUT (0b001) */
  regs[REG_GPSET0] = (1u << (uint32_t)clk_pin);
  const uint32_t clk_reg = REG_GPFSEL0 + (uint32_t)(clk_pin / 10);
  const uint32_t clk_shift = (uint32_t)((clk_pin % 10) * 3);
  regs[clk_reg] = (regs[clk_reg] & ~(7u << clk_shift)) | (1u << clk_shift);
  return 0;
}

#ifndef SYNC2W_SHARED_LIB

/* -------------------------------------------------------------------------
 * Timing, /dev/gpiomem driver, protocol engine, and POSIX PTY bridge
 * ------------------------------------------------------------------------- */
static volatile sig_atomic_t g_stop_requested = 0;

static void on_signal(int sig) {
  (void)sig;
  g_stop_requested = 1;
}

static inline uint64_t now_ns(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static inline uint64_t busy_wait_until_ns(uint64_t target_ns) {
  uint64_t t = now_ns();
  while (t < target_ns) {
    t = now_ns();
  }
  return t;
}

static void sleep_us(uint32_t us) {
  struct timespec ts;
  ts.tv_sec = (time_t)(us / 1000000u);
  ts.tv_nsec = (long)((us % 1000000u) * 1000u);
  nanosleep(&ts, NULL);
}

static void sleep_ms(uint32_t ms) {
  sleep_us(ms * 1000u);
}

typedef struct {
  int fd;
  volatile uint32_t* regs;
  int clk_pin;
  int miso_pin;
  uint32_t clk_mask;
  uint32_t miso_mask;
  uint32_t half_period_ns;
  int bcm23_corrected;
  /* Optional deterministic virtual-clock hooks (NULL in production) */
  uint64_t (*now_hook_ns)(void* ctx);
  void (*wait_hook_ns)(void* ctx, uint64_t target_ns);
  void (*edge_hook)(void* ctx, bool high, uint64_t ts_ns);
  void* hook_ctx;
} GpioMemCtx;

static int gpiomem_open(GpioMemCtx* g,
                        const char* path,
                        int clk_pin,
                        int miso_pin,
                        uint32_t half_period_ns) {
  memset(g, 0, sizeof(*g));
  g->fd = -1;
  g->clk_pin = clk_pin;
  g->miso_pin = miso_pin;
  g->clk_mask = (1u << (uint32_t)clk_pin);
  g->miso_mask = (1u << (uint32_t)miso_pin);
  g->half_period_ns = half_period_ns;

  int flags = O_RDWR;
#ifdef O_SYNC
  flags |= O_SYNC;
#endif
  g->fd = open(path, flags);
  if (g->fd < 0) {
    fprintf(stderr, "sync2w_fast: open(%s) failed: %s\n", path, strerror(errno));
    return -1;
  }
  void* map = mmap(NULL, GPIOMEM_MAP_BYTES, PROT_READ | PROT_WRITE, MAP_SHARED, g->fd, 0);
  if (map == MAP_FAILED) {
    fprintf(stderr, "sync2w_fast: mmap(%s) failed: %s\n", path, strerror(errno));
    close(g->fd);
    g->fd = -1;
    return -1;
  }
  g->regs = (volatile uint32_t*)map;
  if (sync2w_gpiomem_setup_buffer(g->regs, clk_pin, miso_pin, &g->bcm23_corrected) != 0) {
    munmap((void*)g->regs, GPIOMEM_MAP_BYTES);
    close(g->fd);
    g->regs = NULL;
    g->fd = -1;
    return -1;
  }
  if (g->bcm23_corrected) {
    fprintf(stderr, "sync2w_fast: WARNING corrected BCM23 (EXT #3) back to INPUT (C-01)\n");
  }
  return 0;
}

static void gpiomem_close(GpioMemCtx* g) {
  if (g->regs) {
    /* Return CLK & MISO to INPUT; verify BCM23 remains INPUT */
    const uint32_t clk_reg = REG_GPFSEL0 + (uint32_t)(g->clk_pin / 10);
    const uint32_t clk_shift = (uint32_t)((g->clk_pin % 10) * 3);
    g->regs[clk_reg] = g->regs[clk_reg] & ~(7u << clk_shift);

    const uint32_t rst_reg = REG_GPFSEL0 + (uint32_t)(PROTECTED_RST_PIN / 10);
    const uint32_t rst_shift = (uint32_t)((PROTECTED_RST_PIN % 10) * 3);
    g->regs[rst_reg] = g->regs[rst_reg] & ~(7u << rst_shift);

    munmap((void*)g->regs, GPIOMEM_MAP_BYTES);
    g->regs = NULL;
  }
  if (g->fd >= 0) {
    close(g->fd);
    g->fd = -1;
  }
}

static inline uint64_t gpio_now_ns(const GpioMemCtx* g) {
  return g->now_hook_ns ? g->now_hook_ns(g->hook_ctx) : now_ns();
}

static inline uint64_t gpio_wait_until_ns(GpioMemCtx* g, uint64_t target_ns) {
  if (g->wait_hook_ns) {
    g->wait_hook_ns(g->hook_ctx, target_ns);
    return gpio_now_ns(g);
  }
  return busy_wait_until_ns(target_ns);
}

static inline void gpio_set_clk(GpioMemCtx* g, bool high) {
  g->regs[high ? REG_GPSET0 : REG_GPCLR0] = g->clk_mask;
  if (g->edge_hook) {
    g->edge_hook(g->hook_ctx, high, gpio_now_ns(g));
  }
}

static inline uint32_t gpio_emit_pulse_us(GpioMemCtx* g, uint32_t high_us, uint32_t low_gap_us) {
  uint64_t t0 = gpio_now_ns(g);
  gpio_set_clk(g, true);
  uint64_t t_post_rise = gpio_now_ns(g);
  (void)gpio_wait_until_ns(g, t_post_rise + (uint64_t)high_us * 1000ULL);
  gpio_set_clk(g, false);
  uint64_t t_fall = gpio_now_ns(g);
  uint32_t actual_us = (t_fall >= t0) ? (uint32_t)((t_fall - t0) / 1000ULL) : 0u;
  if (low_gap_us > 0u) {
    (void)gpio_wait_until_ns(g, t_fall + (uint64_t)low_gap_us * 1000ULL);
  }
  return actual_us;
}

static inline uint8_t gpio_clock_read_byte(GpioMemCtx* g, uint32_t* out_max_high_us) {
  const uint32_t clk_mask = g->clk_mask;
  const uint32_t miso_mask = g->miso_mask;
  const uint64_t half_ns = g->half_period_ns;
  volatile uint32_t* regs = g->regs;

  uint32_t max_high_us = 0u;
  uint8_t val = 0u;
  if (__builtin_expect(g->edge_hook != NULL, 0)) {
    for (int b = 0; b < 8; ++b) {
      uint64_t t_rise = gpio_now_ns(g);
      gpio_set_clk(g, true);
      uint64_t t_post_rise = gpio_now_ns(g);
      (void)gpio_wait_until_ns(g, t_post_rise + half_ns);
      uint8_t bit = (regs[REG_GPLEV0] & miso_mask) ? 1u : 0u;
      gpio_set_clk(g, false);
      uint64_t t_fall = gpio_now_ns(g);
      uint32_t high_us = (t_fall >= t_rise) ? (uint32_t)((t_fall - t_rise) / 1000ULL) : 0u;
      if (high_us > max_high_us) {
        max_high_us = high_us;
      }
      val = (uint8_t)((val << 1u) | bit);
      (void)gpio_wait_until_ns(g, t_fall + half_ns);
    }
    if (out_max_high_us) {
      *out_max_high_us = max_high_us;
    }
    return val;
  }

  for (int b = 0; b < 8; ++b) {
    uint64_t t_rise = now_ns();
    regs[REG_GPSET0] = clk_mask;
    uint64_t t_post_rise = now_ns();
    busy_wait_until_ns(t_post_rise + half_ns);
    uint8_t bit = (regs[REG_GPLEV0] & miso_mask) ? 1u : 0u;
    regs[REG_GPCLR0] = clk_mask;
    uint64_t t_fall = now_ns();
    uint32_t high_us = (uint32_t)((t_fall - t_rise) / 1000ULL);
    if (high_us > max_high_us) {
      max_high_us = high_us;
    }
    val = (uint8_t)((val << 1u) | bit);
    busy_wait_until_ns(t_fall + half_ns);
  }
  if (out_max_high_us) {
    *out_max_high_us = max_high_us;
  }
  return val;
}

static bool gpio_bitbang_uart_tx(GpioMemCtx* g, const uint8_t* data, size_t len, uint32_t baud) {
  const uint64_t bit_ns = (1000000000ULL + baud / 2u) / baud;
  const uint64_t max_jitter_ns = bit_ns / 2u;

  gpio_set_clk(g, true);
  busy_wait_until_ns(now_ns() + 2000000ULL); /* 2 ms idle mark */

  for (size_t i = 0; i < len; ++i) {
    uint8_t byte = data[i];
    uint64_t t_next = now_ns() + bit_ns;
    gpio_set_clk(g, false); /* Start bit */
    uint64_t now = busy_wait_until_ns(t_next);
    if ((now - t_next) > max_jitter_ns) {
      gpio_set_clk(g, true);
      return false;
    }
    for (int b = 0; b < 8; ++b) {
      gpio_set_clk(g, ((byte >> b) & 1u) != 0u);
      t_next += bit_ns;
      now = busy_wait_until_ns(t_next);
      if ((now - t_next) > max_jitter_ns) {
        gpio_set_clk(g, true);
        return false;
      }
    }
    gpio_set_clk(g, true); /* Stop bit */
    t_next += bit_ns;
    busy_wait_until_ns(t_next);
  }
  return true;
}

/* -------------------------------------------------------------------------
 * Host SYNC-2W C Engine + PTY ring buffer
 * ------------------------------------------------------------------------- */
typedef struct {
  GpioMemCtx* gpio;
  Sync2wStats stats;
  uint8_t next_dl_seq;
  bool has_last_tx_seq;
  uint8_t last_tx_seq;
  uint32_t consecutive_bad_frames;
  bool last_chunk_saw_peer;
  bool connected;

  uint8_t rx_ring[RX_RING_CAP];
  size_t rx_head;
  size_t rx_tail;
  size_t rx_count;
  uint64_t pty_rx_dropped;

  uint8_t tx_pending[TX_PENDING_CAP];
  size_t tx_pending_len;
} Sync2wEngineC;

static void engine_enqueue_rx(Sync2wEngineC* eng, const uint8_t* data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    if (eng->rx_count == RX_RING_CAP) {
      eng->rx_tail = (eng->rx_tail + 1u) & (RX_RING_CAP - 1u);
      eng->rx_count--;
      eng->pty_rx_dropped++;
    }
    eng->rx_ring[eng->rx_head] = data[i];
    eng->rx_head = (eng->rx_head + 1u) & (RX_RING_CAP - 1u);
    eng->rx_count++;
  }
}

static void engine_flush_pty(Sync2wEngineC* eng, int master_fd) {
  while (eng->rx_count > 0 && master_fd >= 0) {
    size_t contig = RX_RING_CAP - eng->rx_tail;
    if (contig > eng->rx_count) {
      contig = eng->rx_count;
    }
    if (contig > 4096u) {
      contig = 4096u;
    }
    ssize_t wr = write(master_fd, eng->rx_ring + eng->rx_tail, contig);
    if (wr > 0) {
      eng->rx_tail = (eng->rx_tail + (size_t)wr) & (RX_RING_CAP - 1u);
      eng->rx_count -= (size_t)wr;
    } else if (wr < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EIO)) {
      break;
    } else {
      break;
    }
  }
}

static void engine_note_bad_uplink(Sync2wEngineC* eng) {
  eng->consecutive_bad_frames++;
  if (eng->connected && eng->consecutive_bad_frames >= SYNC2W_MAX_BAD_FRAMES) {
    eng->connected = false;
    eng->consecutive_bad_frames = 0u;
  }
}

static void engine_recover_long_preempt(Sync2wEngineC* eng) {
  /*
   * Hold CLK LOW for >2000 us firmware exit gap max so repeated OS preemptions
   * can never chain into a 3-pulse EXIT_TO_UART streak, then emit NAK_RETRY to
   * re-align C5 to UplinkSpi bit 0 while keeping eng->connected intact.
   */
  eng->stats.preempt_recoveries++;
  gpio_set_clk(eng->gpio, false);
  (void)gpio_wait_until_ns(eng->gpio,
                           gpio_now_ns(eng->gpio) + (uint64_t)SYNC2W_RESYNC_GUARD_LOW_US * 1000ULL);
  uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
  if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
    eng->stats.preempt_recoveries++;
    gpio_set_clk(eng->gpio, false);
    (void)gpio_wait_until_ns(
        eng->gpio, gpio_now_ns(eng->gpio) + (uint64_t)SYNC2W_RESYNC_GUARD_LOW_US * 1000ULL);
  }
}

static void engine_emit_uplink_ack(Sync2wEngineC* eng, bool has_data) {
  if (!has_data) {
    uint32_t ack_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_ACK_TARGET_US, 100u);
    if (ack_dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
    } else if (ack_dt < SYNC2W_ACK_SAFE_MIN || ack_dt > SYNC2W_ACK_SAFE_MAX) {
      eng->stats.preempt_recoveries++;
      uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
      if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
        engine_recover_long_preempt(eng);
      }
    }
    return;
  }

  /* SYNC-2W v2 dual-pulse ACK_DATA (2x 160..340 us separated by 15..250 us LOW gap) */
  uint64_t t0 = gpio_now_ns(eng->gpio);
  uint32_t dt1 = gpio_emit_pulse_us(eng->gpio, SYNC2W_ACK_TARGET_US, SYNC2W_ACK_DATA_GAP_US);
  if (dt1 >= SYNC2W_PREEMPT_RESYNC_US) {
    engine_recover_long_preempt(eng);
    return;
  }
  if (dt1 < SYNC2W_ACK_SAFE_MIN || dt1 > SYNC2W_ACK_SAFE_MAX) {
    eng->stats.preempt_recoveries++;
    uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
    if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
    }
    return;
  }

  uint64_t t_after = gpio_now_ns(eng->gpio);
  uint64_t total_us = (t_after >= t0) ? ((t_after - t0) / 1000ULL) : 0ULL;
  uint64_t gap_us = (total_us >= (uint64_t)dt1) ? (total_us - (uint64_t)dt1) : 0ULL;
  if (gap_us < SYNC2W_ACK_GAP_SAFE_MIN || gap_us > SYNC2W_ACK_GAP_SAFE_MAX) {
    /* First pulse already reloaded original data frame at bit 0; next poll deduplicates */
    eng->stats.preempt_recoveries++;
    return;
  }

  uint32_t dt2 = gpio_emit_pulse_us(eng->gpio, SYNC2W_ACK_TARGET_US, 100u);
  if (dt2 >= SYNC2W_PREEMPT_RESYNC_US) {
    engine_recover_long_preempt(eng);
  } else if (dt2 < SYNC2W_ACK_SAFE_MIN || dt2 > SYNC2W_ACK_SAFE_MAX) {
    eng->stats.preempt_recoveries++;
    uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
    if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
    }
  }
}

static void engine_sleep_ms(Sync2wEngineC* eng, uint32_t ms) {
  if (eng->gpio && eng->gpio->wait_hook_ns) {
    (void)gpio_wait_until_ns(eng->gpio, gpio_now_ns(eng->gpio) + (uint64_t)ms * 1000000ULL);
    return;
  }
  sleep_ms(ms);
}

static void engine_send_exit(Sync2wEngineC* eng) {
  gpio_set_clk(eng->gpio, false);
  (void)gpio_wait_until_ns(eng->gpio,
                           gpio_now_ns(eng->gpio) + (uint64_t)SYNC2W_RESYNC_GUARD_LOW_US * 1000ULL);

  uint32_t streak = 0u;
  uint64_t prev_pre_fall_ns = 0ULL;
  uint64_t prev_post_fall_ns = 0ULL;
  bool have_prev_fall = false;
  for (uint32_t i = 0u; i < SYNC2W_EXIT_PULSE_COUNT + 6u; ++i) {
    uint64_t t_pre_rise = gpio_now_ns(eng->gpio);
    gpio_set_clk(eng->gpio, true);
    uint64_t t_post_rise = gpio_now_ns(eng->gpio);
    if (streak > 0u && have_prev_fall) {
      uint64_t min_gap_us =
          (t_pre_rise >= prev_post_fall_ns) ? ((t_pre_rise - prev_post_fall_ns) / 1000ULL) : 0ULL;
      uint64_t max_gap_us =
          (t_post_rise >= prev_pre_fall_ns) ? ((t_post_rise - prev_pre_fall_ns) / 1000ULL) : 0ULL;
      if (min_gap_us < 45ULL || max_gap_us > 1900ULL) {
        streak = 0u;
      }
    }

    (void)gpio_wait_until_ns(eng->gpio, t_post_rise + (uint64_t)SYNC2W_EXIT_TARGET_US * 1000ULL);
    uint64_t t_pre_fall = gpio_now_ns(eng->gpio);
    gpio_set_clk(eng->gpio, false);
    uint64_t t_post_fall = gpio_now_ns(eng->gpio);

    uint64_t min_high_us =
        (t_pre_fall >= t_post_rise) ? ((t_pre_fall - t_post_rise) / 1000ULL) : 0ULL;
    prev_pre_fall_ns = t_pre_fall;
    prev_post_fall_ns = t_post_fall;
    have_prev_fall = true;

    if (min_high_us >= 3100ULL) {
      streak++;
    } else {
      streak = 0u;
    }
    (void)gpio_wait_until_ns(eng->gpio, t_post_fall + (uint64_t)SYNC2W_EXIT_GAP_US * 1000ULL);
    if (streak >= SYNC2W_EXIT_PULSE_COUNT) {
      break;
    }
  }

  gpio_set_clk(eng->gpio, true);
  eng->connected = false;
}

static bool engine_poll_uplink(Sync2wEngineC* eng,
                               int master_fd,
                               bool* out_more_tx,
                               Sync2wUplinkMetaC* out_meta) {
  uint8_t frame[SYNC2W_FRAME_BYTES];
  uint32_t dt = 0u;
  if (out_more_tx) *out_more_tx = false;
  if (out_meta) memset(out_meta, 0, sizeof(*out_meta));

  uint8_t b0 = gpio_clock_read_byte(eng->gpio, &dt);
  if (dt >= SYNC2W_PREEMPT_RESYNC_US) {
    engine_recover_long_preempt(eng);
    return false;
  }
  if (dt >= SYNC2W_PREEMPT_CLK_WARN) {
    eng->stats.preempt_recoveries++;
    uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
    if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
    }
    return false;
  }

  if (b0 == SYNC2W_EMPTY_MAGIC) {
    eng->consecutive_bad_frames = 0u;
    eng->stats.uplink_empty_fast++;
    engine_emit_uplink_ack(eng, false);
    if (out_meta) {
      out_meta->magic = 0u;
      out_meta->is_empty_fast = 1u;
      out_meta->crc_ok = 1u;
    }
    return false;
  }

  if (b0 != SYNC2W_UPLINK_MAGIC) {
    eng->stats.uplink_crc_retries++;
    engine_note_bad_uplink(eng);
    uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
    if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
    }
    return false;
  }

  frame[0] = b0;
  for (size_t i = 1; i < SYNC2W_FRAME_BYTES; ++i) {
    uint8_t bi = gpio_clock_read_byte(eng->gpio, &dt);
    if (dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
      return false;
    }
    if (dt >= SYNC2W_PREEMPT_CLK_WARN) {
      eng->stats.preempt_recoveries++;
      uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
      if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
        engine_recover_long_preempt(eng);
      }
      return false;
    }
    frame[i] = bi;
  }

  Sync2wUplinkMetaC meta;
  if (!sync2w_decode_uplink(frame, &meta)) {
    eng->stats.uplink_crc_retries++;
    engine_note_bad_uplink(eng);
    uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
    if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
    }
    return false;
  }
  eng->consecutive_bad_frames = 0u;
  if (out_meta) {
    *out_meta = meta;
  }

  bool got_payload = false;
  bool has_data = (meta.payload_len > 0u);
  if (has_data) {
    if (eng->has_last_tx_seq && meta.tx_seq == eng->last_tx_seq) {
      eng->stats.uplink_dup_frames++;
    } else {
      eng->has_last_tx_seq = true;
      eng->last_tx_seq = meta.tx_seq;
      engine_enqueue_rx(eng, frame + 5, meta.payload_len);
      engine_flush_pty(eng, master_fd);
      eng->stats.uplink_data_frames++;
      eng->stats.rx_bytes += meta.payload_len;
      got_payload = true;
    }
  } else {
    eng->stats.uplink_ack_frames++;
  }

  engine_emit_uplink_ack(eng, has_data);
  if (out_more_tx) {
    *out_more_tx = ((meta.flags & SYNC2W_FLAG_MORE_TX) != 0u);
  }
  return got_payload;
}

static int engine_emit_dl_bits(Sync2wEngineC* eng, const uint8_t* wire, size_t flen) {
  for (size_t i = 0; i < flen; ++i) {
    for (int shift = 7; shift >= 0; --shift) {
      uint8_t bit = (uint8_t)((wire[i] >> shift) & 1u);
      uint32_t target = bit ? SYNC2W_DL_BIT1_TARGET_US : SYNC2W_DL_BIT0_TARGET_US;
      uint32_t actual = gpio_emit_pulse_us(eng->gpio, target, 12u);
      if (actual >= SYNC2W_PREEMPT_RESYNC_US) {
        engine_recover_long_preempt(eng);
        return -3; /* resynced back to UplinkSpi without disconnecting */
      }
      if (bit) {
        if (actual < SYNC2W_DL_BIT1_SAFE_MIN || actual > SYNC2W_DL_BIT1_SAFE_MAX) {
          return (actual >= SYNC2W_DL_EXITED_SUSPECT_US) ? -2 : -1;
        }
      } else {
        if (actual < SYNC2W_DL_BIT0_SAFE_MIN || actual > SYNC2W_DL_BIT0_SAFE_MAX) {
          return (actual >= SYNC2W_DL_EXITED_SUSPECT_US) ? -2 : -1;
        }
      }
    }
  }
  return 0;
}

static bool engine_send_dl_chunk(Sync2wEngineC* eng,
                                 int master_fd,
                                 const uint8_t* payload,
                                 size_t len,
                                 int max_retries) {
  uint8_t wire[SYNC2W_MAX_DL_FRAME_BYTES];
  uint8_t dl_seq = eng->next_dl_seq;
  size_t flen = sync2w_encode_downlink(dl_seq, payload, len, wire, sizeof(wire));
  eng->last_chunk_saw_peer = false;
  if (flen == 0) {
    return false;
  }

  int err_attempt = 0;
  uint32_t rx_full_waits = 0u;
  while (err_attempt < max_retries) {
    uint32_t enter_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_ENTER_DL_TARGET_US, 20u);
    if (enter_dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
      eng->stats.downlink_retries++;
      err_attempt++;
      continue;
    }
    if (enter_dt < 455u || enter_dt > 710u) {
      uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 20u);
      if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
        engine_recover_long_preempt(eng);
      }
      eng->stats.downlink_retries++;
      err_attempt++;
      continue;
    }

    bool bits_sent = false;
    bool left_dl = false;
    bool resynced_long = false;
    for (int r = 0; r < 12; ++r) {
      int rc = engine_emit_dl_bits(eng, wire, flen);
      if (rc == 0) {
        bits_sent = true;
        break;
      }
      if (rc == -3) {
        left_dl = true;
        resynced_long = true;
        break;
      }
      if (rc == -2) {
        left_dl = true;
        break;
      }
      eng->stats.downlink_restarts++;
      uint32_t rst_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_ENTER_DL_TARGET_US, 20u);
      if (rst_dt >= SYNC2W_PREEMPT_RESYNC_US) {
        engine_recover_long_preempt(eng);
        left_dl = true;
        resynced_long = true;
        break;
      }
      if (rst_dt < 455u || rst_dt > 710u) {
        left_dl = true;
        break;
      }
    }

    if (bits_sent) {
      uint32_t c_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_COMMIT_TARGET_US, 100u);
      if (c_dt >= SYNC2W_PREEMPT_RESYNC_US) {
        engine_recover_long_preempt(eng);
      } else if (c_dt < SYNC2W_ACK_SAFE_MIN || c_dt > SYNC2W_ACK_SAFE_MAX) {
        /* COMMIT missed safe 165..330us window -> resync back to UplinkSpi */
        eng->stats.preempt_recoveries++;
        uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
        if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
          engine_recover_long_preempt(eng);
        }
      }
    } else if (!left_dl) {
      uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
      if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
        engine_recover_long_preempt(eng);
      }
      eng->stats.downlink_retries++;
      err_attempt++;
      continue;
    } else if (!resynced_long) {
      uint32_t nak_dt = gpio_emit_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, 100u);
      if (nak_dt >= SYNC2W_PREEMPT_RESYNC_US) {
        engine_recover_long_preempt(eng);
      }
    }

    bool backed_off_rx_full = false;
    for (int poll_i = 0; poll_i < 3; ++poll_i) {
      Sync2wUplinkMetaC meta;
      bool more = false;
      (void)engine_poll_uplink(eng, master_fd, &more, &meta);
      if (meta.crc_ok) {
        eng->last_chunk_saw_peer = true;
        if (!meta.is_empty_fast) {
          if (meta.rx_ack_seq == dl_seq && (meta.flags & SYNC2W_FLAG_DL_ERR) == 0u) {
            eng->next_dl_seq = (uint8_t)(dl_seq + 1u);
            eng->stats.downlink_frames_ok++;
            eng->stats.tx_bytes += len;
            return true;
          }
          if ((meta.flags & SYNC2W_FLAG_RX_FULL) != 0u &&
              (meta.flags & SYNC2W_FLAG_DL_ERR) == 0u &&
              rx_full_waits < SYNC2W_MAX_RX_FULL_WAITS) {
            rx_full_waits++;
            backed_off_rx_full = true;
            engine_sleep_ms(eng, 4u);
            Sync2wUplinkMetaC m2;
            bool more2 = false;
            (void)engine_poll_uplink(eng, master_fd, &more2, &m2);
            if (m2.crc_ok) {
              eng->last_chunk_saw_peer = true;
            }
          }
          break;
        }
      }
    }

    if (backed_off_rx_full) {
      continue;
    }

    err_attempt++;
    eng->stats.downlink_retries++;
    if (err_attempt >= 3) {
      engine_sleep_ms(eng, 1u);
    }
  }
  return false;
}

static size_t engine_send_dl_progress(Sync2wEngineC* eng,
                                      int master_fd,
                                      const uint8_t* data,
                                      size_t len,
                                      bool* out_saw_peer) {
  size_t off = 0;
  while (off < len) {
    size_t chunk = len - off;
    if (chunk > SYNC2W_DL_TX_CHUNK) {
      chunk = SYNC2W_DL_TX_CHUNK;
    }
    if (!engine_send_dl_chunk(eng, master_fd, data + off, chunk, 8)) {
      if (out_saw_peer) *out_saw_peer = eng->last_chunk_saw_peer;
      return off;
    }
    off += chunk;
  }
  if (out_saw_peer) *out_saw_peer = true;
  return off;
}

static bool engine_handshake(Sync2wEngineC* eng, bool reset_first) {
  static const uint8_t kEnterCmd[] = "\n#SYNC2W,1*7F\n";
  if (reset_first) {
    engine_send_exit(eng);
    sleep_ms(30u);
  }
  for (int attempt = 0; attempt < 8 && !g_stop_requested; ++attempt) {
    eng->next_dl_seq = 0u;
    eng->has_last_tx_seq = false;
    eng->last_tx_seq = 0u;
    eng->consecutive_bad_frames = 0u;

    if (!gpio_bitbang_uart_tx(eng->gpio, kEnterCmd, sizeof(kEnterCmd) - 1u, 115200u)) {
      sleep_ms(10u);
      continue;
    }
    sleep_ms(25u);
    gpio_set_clk(eng->gpio, false);
    busy_wait_until_ns(now_ns() + 200000ULL);

    if (engine_send_dl_chunk(eng, -1, NULL, 0u, 2)) {
      eng->connected = true;
      eng->consecutive_bad_frames = 0u;
      eng->stats.handshakes++;
      return true;
    }
    engine_send_exit(eng);
    sleep_ms(30u);
  }
  return false;
}

/* -------------------------------------------------------------------------
 * POSIX PTY setup (pure libc posix_openpt, no -lutil required)
 * ------------------------------------------------------------------------- */
typedef struct {
  int master_fd;
  int slave_keepalive_fd;
  char slave_path[PATH_MAX];
  char symlink_path[PATH_MAX];
} PtyBridgeC;

static void configure_raw_fd(int fd) {
  struct termios tio;
  if (tcgetattr(fd, &tio) == 0) {
    tio.c_iflag = 0;
    tio.c_oflag = 0;
    tio.c_cflag = CS8 | CREAD | CLOCAL;
    tio.c_lflag = 0;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    tcsetattr(fd, TCSANOW, &tio);
  }
}

static int pty_open_bridge(PtyBridgeC* p, const char* symlink_path) {
  memset(p, 0, sizeof(*p));
  p->master_fd = -1;
  p->slave_keepalive_fd = -1;

  int mfd = posix_openpt(O_RDWR | O_NOCTTY);
  if (mfd < 0) {
    perror("posix_openpt");
    return -1;
  }
  if (grantpt(mfd) != 0 || unlockpt(mfd) != 0) {
    perror("grantpt/unlockpt");
    close(mfd);
    return -1;
  }
  char* sname = ptsname(mfd);
  if (!sname) {
    perror("ptsname");
    close(mfd);
    return -1;
  }
  int sfd = open(sname, O_RDWR | O_NOCTTY);
  if (sfd < 0) {
    perror("open(ptsname)");
    close(mfd);
    return -1;
  }
  configure_raw_fd(sfd);
  configure_raw_fd(mfd);
  int fl = fcntl(mfd, F_GETFL, 0);
  if (fl >= 0) {
    fcntl(mfd, F_SETFL, fl | O_NONBLOCK);
  }
  (void)chmod(sname, 0660);

  /* Atomic symlink replace */
  char tmp_link[PATH_MAX];
  int tn = snprintf(tmp_link, sizeof(tmp_link), "%s.tmp.%ld", symlink_path, (long)getpid());
  if (tn <= 0 || (size_t)tn >= sizeof(tmp_link)) {
    close(sfd);
    close(mfd);
    return -1;
  }
  (void)unlink(tmp_link);
  if (symlink(sname, tmp_link) != 0 || rename(tmp_link, symlink_path) != 0) {
    perror("symlink/rename");
    (void)unlink(tmp_link);
    close(sfd);
    close(mfd);
    return -1;
  }

  p->master_fd = mfd;
  p->slave_keepalive_fd = sfd;
  snprintf(p->slave_path, sizeof(p->slave_path), "%s", sname);
  snprintf(p->symlink_path, sizeof(p->symlink_path), "%s", symlink_path);
  return 0;
}

static void pty_close_bridge(PtyBridgeC* p) {
  if (p->symlink_path[0] != '\0') {
    char target[PATH_MAX];
    ssize_t n = readlink(p->symlink_path, target, sizeof(target) - 1u);
    if (n > 0) {
      target[n] = '\0';
      if (strcmp(target, p->slave_path) == 0) {
        (void)unlink(p->symlink_path);
      }
    }
  }
  if (p->slave_keepalive_fd >= 0) {
    close(p->slave_keepalive_fd);
    p->slave_keepalive_fd = -1;
  }
  if (p->master_fd >= 0) {
    close(p->master_fd);
    p->master_fd = -1;
  }
}

/* -------------------------------------------------------------------------
 * Built-in offline self-test (--self-test, runs on macOS & Linux)
 * ------------------------------------------------------------------------- */
typedef struct {
  uint64_t sim_ns;
  bool clk_high;
  bool in_high;
  uint64_t rise_ns;
  uint64_t last_fall_ns;
  bool has_last_fall;
  uint32_t pulse_count;
  uint32_t pulse_high_us[64];
  uint32_t pulse_low_gap_us[64];
  uint32_t stretch_pulse_idx; /* 1-based; 0 = disabled */
  uint32_t stretch_override_us;
  /* Optional simulated MISO frame shifter for closed-loop engine_poll_uplink tests */
  volatile uint32_t* regs;
  uint32_t miso_mask;
  bool miso_enabled;
  uint8_t miso_frame[SYNC2W_FRAME_BYTES];
  uint32_t miso_bit_idx;
  uint32_t rx_full_Countdown;
  uint8_t expected_dl_ack_seq;
} SelfTestSimClk;

static void selftest_update_miso_pin(SelfTestSimClk* s) {
  if (!s->regs || !s->miso_enabled) {
    return;
  }
  uint32_t byte_i = s->miso_bit_idx / 8u;
  uint32_t bit_in_byte = 7u - (s->miso_bit_idx % 8u);
  uint8_t bit = (byte_i < SYNC2W_FRAME_BYTES) ? ((s->miso_frame[byte_i] >> bit_in_byte) & 1u) : 1u;
  if (bit) {
    s->regs[REG_GPLEV0] |= s->miso_mask;
  } else {
    s->regs[REG_GPLEV0] &= ~s->miso_mask;
  }
}

static uint64_t selftest_now_ns(void* ctx) {
  return ((SelfTestSimClk*)ctx)->sim_ns;
}

static void selftest_wait_ns(void* ctx, uint64_t target_ns) {
  SelfTestSimClk* s = (SelfTestSimClk*)ctx;
  if (s->in_high && s->stretch_pulse_idx > 0u &&
      (s->pulse_count + 1u) == s->stretch_pulse_idx) {
    uint64_t forced = s->rise_ns + (uint64_t)s->stretch_override_us * 1000ULL;
    s->sim_ns = forced;
    s->stretch_pulse_idx = 0u;
    return;
  }
  if (target_ns > s->sim_ns) {
    s->sim_ns = target_ns;
  }
}

static void selftest_edge_hook(void* ctx, bool high, uint64_t ts_ns) {
  SelfTestSimClk* s = (SelfTestSimClk*)ctx;
  if (high == s->clk_high) {
    return;
  }
  s->clk_high = high;
  if (high) {
    s->in_high = true;
    s->rise_ns = ts_ns;
    if (s->has_last_fall && s->pulse_count < 64u) {
      s->pulse_low_gap_us[s->pulse_count] = (uint32_t)((ts_ns - s->last_fall_ns) / 1000ULL);
    }
  } else if (s->in_high) {
    s->in_high = false;
    uint32_t width_us = (uint32_t)((ts_ns - s->rise_ns) / 1000ULL);
    if (s->pulse_count < 64u) {
      s->pulse_high_us[s->pulse_count] = width_us;
      s->pulse_count++;
    }
    s->last_fall_ns = ts_ns;
    s->has_last_fall = true;
    if (s->miso_enabled) {
      if (width_us < 110u) {
        s->miso_bit_idx++;
        selftest_update_miso_pin(s);
      } else if (width_us >= 160u && width_us <= 340u) {
        if (s->rx_full_Countdown > 0u) {
          s->rx_full_Countdown--;
          memset(s->miso_frame, 0, sizeof(s->miso_frame));
          s->miso_frame[0] = 0xA5u;
          if (s->rx_full_Countdown > 0u) {
            s->miso_frame[1] = (SYNC2W_PROTO_VER << 4u) | SYNC2W_FLAG_RX_FULL;
            s->miso_frame[3] = 0xFFu;
          } else {
            s->miso_frame[1] = (SYNC2W_PROTO_VER << 4u);
            s->miso_frame[3] = s->expected_dl_ack_seq;
          }
          uint16_t fcrc = sync2w_crc16_ccitt(s->miso_frame, 62u);
          s->miso_frame[62] = (uint8_t)(fcrc >> 8u);
          s->miso_frame[63] = (uint8_t)(fcrc & 0xFFu);
        }
        s->miso_bit_idx = 0u;
        selftest_update_miso_pin(s);
      } else if (width_us >= 900u) {
        s->miso_bit_idx = 0u;
        selftest_update_miso_pin(s);
      }
    }
  }
}

static int run_self_test(void) {
  /* 1. CRC-16/CCITT-FALSE known test vector "123456789" -> 0x29B1 */
  const uint8_t tv[] = "123456789";
  uint16_t crc = sync2w_crc16_ccitt(tv, 9u);
  if (crc != 0x29B1u) {
    fprintf(stderr, "SELF-TEST FAIL: CRC16 expected 0x29B1, got 0x%04X\n", crc);
    return 1;
  }

  /* 2. Downlink encode/verify */
  uint8_t dl[SYNC2W_MAX_DL_FRAME_BYTES];
  const uint8_t payload[] = "#HELLO\n";
  size_t flen = sync2w_encode_downlink(0x42u, payload, 7u, dl, sizeof(dl));
  if (flen != 12u || dl[0] != 0x5Au || dl[1] != 0x42u || dl[2] != 7u) {
    fprintf(stderr, "SELF-TEST FAIL: downlink header mismatch\n");
    return 1;
  }
  uint16_t dl_crc = sync2w_crc16_ccitt(dl, 10u);
  uint16_t got_dl_crc = (uint16_t)(((uint16_t)dl[10] << 8u) | dl[11]);
  if (dl_crc != got_dl_crc) {
    fprintf(stderr, "SELF-TEST FAIL: downlink CRC mismatch\n");
    return 1;
  }

  /* 3. Uplink decode (empty fast + valid v2 data + legacy v1 rejection + corrupted CRC) */
  uint8_t up[SYNC2W_FRAME_BYTES];
  memset(up, 0, sizeof(up));
  Sync2wUplinkMetaC meta;
  if (!sync2w_decode_uplink(up, &meta) || !meta.is_empty_fast) {
    fprintf(stderr, "SELF-TEST FAIL: empty fast uplink failed\n");
    return 1;
  }
  up[0] = 0xA5u;
  up[1] = (SYNC2W_PROTO_VER << 4u) | SYNC2W_FLAG_MORE_TX;
  up[2] = 0x17u;
  up[3] = 0x42u;
  up[4] = 5u;
  memcpy(up + 5, "HELLO", 5u);
  uint16_t ucrc = sync2w_crc16_ccitt(up, 62u);
  up[62] = (uint8_t)(ucrc >> 8u);
  up[63] = (uint8_t)(ucrc & 0xFFu);
  if (!sync2w_decode_uplink(up, &meta) || meta.is_empty_fast ||
      meta.version != 2u ||
      meta.tx_seq != 0x17u || meta.rx_ack_seq != 0x42u || meta.payload_len != 5u) {
    fprintf(stderr, "SELF-TEST FAIL: valid v2 uplink decode failed\n");
    return 1;
  }
  /* Legacy v1 frame with valid CRC MUST be rejected */
  uint8_t up_v1[SYNC2W_FRAME_BYTES];
  memcpy(up_v1, up, sizeof(up_v1));
  up_v1[1] = (1u << 4u) | SYNC2W_FLAG_MORE_TX;
  uint16_t v1_crc = sync2w_crc16_ccitt(up_v1, 62u);
  up_v1[62] = (uint8_t)(v1_crc >> 8u);
  up_v1[63] = (uint8_t)(v1_crc & 0xFFu);
  if (sync2w_decode_uplink(up_v1, &meta) != 0) {
    fprintf(stderr, "SELF-TEST FAIL: legacy ver=1 uplink frame was not rejected\n");
    return 1;
  }
  up[10] ^= 0x01u;
  if (sync2w_decode_uplink(up, &meta) != 0) {
    fprintf(stderr, "SELF-TEST FAIL: corrupted uplink unexpectedly passed\n");
    return 1;
  }

  /* 4. Pin guards & C-01 BCM23=INPUT enforcement on synthetic gpiomem */
  char err[256];
  if (sync2w_validate_pins(23, 22, 0, err, sizeof(err)) == 0) {
    fprintf(stderr, "SELF-TEST FAIL: BCM23 clk_pin was not blocked\n");
    return 1;
  }
  if (sync2w_validate_pins(7, 23, 0, err, sizeof(err)) == 0) {
    fprintf(stderr, "SELF-TEST FAIL: BCM23 miso_pin was not blocked\n");
    return 1;
  }
  if (sync2w_validate_pins(14, 22, 0, err, sizeof(err)) == 0) {
    fprintf(stderr, "SELF-TEST FAIL: BCM14 GNSS pin was not blocked\n");
    return 1;
  }
  if (sync2w_validate_pins(7, 22, 0, err, sizeof(err)) != 0) {
    fprintf(stderr, "SELF-TEST FAIL: valid pins 7/22 rejected: %s\n", err);
    return 1;
  }

  uint32_t fake_regs[GPIOMEM_MAP_BYTES / 4u];
  memset(fake_regs, 0, sizeof(fake_regs));
  /* Dirty BCM23 as OUTPUT (0b001 at GPFSEL2 bits [11:9]) and BCM22 as OUTPUT */
  fake_regs[REG_GPFSEL0 + 2u] = (1u << 9u) | (1u << 6u);
  int corrected = 0;
  if (sync2w_gpiomem_setup_buffer(fake_regs, 7, 22, &corrected) != 0) {
    fprintf(stderr, "SELF-TEST FAIL: gpiomem_setup_buffer failed\n");
    return 1;
  }
  if (!corrected ||
      ((fake_regs[REG_GPFSEL0 + 2u] >> 9u) & 7u) != 0u ||
      ((fake_regs[REG_GPFSEL0 + 2u] >> 6u) & 7u) != 0u ||
      ((fake_regs[REG_GPFSEL0 + 0u] >> 21u) & 7u) != 1u ||
      (fake_regs[REG_GPSET0] & (1u << 23u)) != 0u ||
      fake_regs[REG_GPSET0] != (1u << 7u)) {
    fprintf(stderr, "SELF-TEST FAIL: gpiomem C-01 register state mismatch\n");
    return 1;
  }

  /* 5. Verify slow half_period_ns (8000 ns) measures per-bit HIGH width (~8 us), not 8-bit sum */
  GpioMemCtx slow_ctx;
  memset(&slow_ctx, 0, sizeof(slow_ctx));
  slow_ctx.regs = fake_regs;
  slow_ctx.clk_pin = 7;
  slow_ctx.miso_pin = 22;
  slow_ctx.clk_mask = 1u << 7u;
  slow_ctx.miso_mask = 1u << 22u;
  slow_ctx.half_period_ns = 8000u;
  uint32_t max_high_us = 0u;
  (void)gpio_clock_read_byte(&slow_ctx, &max_high_us);
  if (max_high_us >= SYNC2W_PREEMPT_CLK_WARN) {
    fprintf(stderr, "SELF-TEST FAIL: per-bit max_high_us=%u falsely tripped preemption warn\n",
            max_high_us);
    return 1;
  }

  /* 6. SYNC-2W v2 C engine waveform & preemption-resync self-tests */
  SelfTestSimClk sim;
  memset(&sim, 0, sizeof(sim));
  sim.sim_ns = 1000000000ULL;
  GpioMemCtx vctx = slow_ctx;
  vctx.now_hook_ns = selftest_now_ns;
  vctx.wait_hook_ns = selftest_wait_ns;
  vctx.edge_hook = selftest_edge_hook;
  vctx.hook_ctx = &sim;

  Sync2wEngineC veng;
  memset(&veng, 0, sizeof(veng));
  veng.gpio = &vctx;
  veng.connected = true;

  /* 6a. Empty/ACK-only uplink emits single 160..340 us pulse; data frame emits dual-pulse ACK_DATA */
  engine_emit_uplink_ack(&veng, false);
  if (sim.pulse_count != 1u || sim.pulse_high_us[0] < 160u || sim.pulse_high_us[0] > 340u) {
    fprintf(stderr, "SELF-TEST FAIL: single-pulse ACK mismatch (count=%u)\n", sim.pulse_count);
    return 1;
  }
  sim.pulse_count = 0u;
  sim.has_last_fall = false;
  engine_emit_uplink_ack(&veng, true);
  if (sim.pulse_count != 2u ||
      sim.pulse_high_us[0] < 160u || sim.pulse_high_us[0] > 340u ||
      sim.pulse_high_us[1] < 160u || sim.pulse_high_us[1] > 340u ||
      sim.pulse_low_gap_us[1] < 15u || sim.pulse_low_gap_us[1] > 250u) {
    fprintf(stderr,
            "SELF-TEST FAIL: dual-pulse ACK_DATA mismatch (count=%u gap=%u)\n",
            sim.pulse_count,
            sim.pulse_low_gap_us[1]);
    return 1;
  }

  /* 6b. Relaxed downlink PWM window (bit 1 stretched to 85 us PASSES; 3500 us RESYNC keeps connected) */
  sim.pulse_count = 0u;
  sim.has_last_fall = false;
  sim.stretch_pulse_idx = 1u;
  sim.stretch_override_us = 85u; /* byte 0x80 MSB is bit 1 -> 85 us inside 28..110 us safe window */
  const uint8_t one_byte = 0x80u;
  if (engine_emit_dl_bits(&veng, &one_byte, 1u) != 0 || !veng.connected) {
    fprintf(stderr, "SELF-TEST FAIL: relaxed 85us bit-1 pulse was rejected\n");
    return 1;
  }

  sim.pulse_count = 0u;
  sim.has_last_fall = false;
  sim.stretch_pulse_idx = 1u;
  sim.stretch_override_us = 3500u; /* >= 2800 us long OS preemption */
  int dl_rc = engine_emit_dl_bits(&veng, &one_byte, 1u);
  if (dl_rc != -3 || !veng.connected || veng.stats.preempt_recoveries == 0u ||
      sim.pulse_count != 2u || sim.pulse_low_gap_us[1] <= 2000u ||
      sim.pulse_high_us[1] < 900u || sim.pulse_high_us[1] > 1600u) {
    fprintf(stderr,
            "SELF-TEST FAIL: >=3000us preemption dropped connection or missed >2000us guard+NAK "
            "(rc=%d connected=%d pulses=%u gap=%u)\n",
            dl_rc,
            (int)veng.connected,
            sim.pulse_count,
            sim.pulse_low_gap_us[1]);
    return 1;
  }

  /* 6c. engine_send_exit emits 3 consecutive >=3000 us pulses separated by 40..2000 us LOW gaps */
  sim.pulse_count = 0u;
  sim.has_last_fall = false;
  engine_send_exit(&veng);
  if (veng.connected || !sim.clk_high || sim.pulse_count != 3u ||
      sim.pulse_high_us[0] < 3000u || sim.pulse_high_us[1] < 3000u || sim.pulse_high_us[2] < 3000u ||
      sim.pulse_low_gap_us[1] < 40u || sim.pulse_low_gap_us[1] > 2000u ||
      sim.pulse_low_gap_us[2] < 40u || sim.pulse_low_gap_us[2] > 2000u) {
    fprintf(stderr,
            "SELF-TEST FAIL: 3-pulse EXIT_TO_UART waveform mismatch (count=%u gaps=%u/%u)\n",
            sim.pulse_count,
            sim.pulse_low_gap_us[1],
            sim.pulse_low_gap_us[2]);
    return 1;
  }

  /* 6d. Closed-loop engine_poll_uplink (v2 data frame + 24 consecutive 0xFF fallback) */
  sim.regs = fake_regs;
  sim.miso_mask = slow_ctx.miso_mask;
  sim.miso_enabled = true;
  vctx.half_period_ns = 1500u;
  gpio_set_clk(&vctx, false);
  memset(&veng, 0, sizeof(veng));
  veng.gpio = &vctx;
  veng.connected = true;

  memset(sim.miso_frame, 0, sizeof(sim.miso_frame));
  sim.miso_frame[0] = 0xA5u;
  sim.miso_frame[1] = (SYNC2W_PROTO_VER << 4u);
  sim.miso_frame[2] = 0x05u;
  sim.miso_frame[3] = 0x00u;
  sim.miso_frame[4] = 4u;
  memcpy(sim.miso_frame + 5, "PONG", 4u);
  uint16_t pcrc = sync2w_crc16_ccitt(sim.miso_frame, 62u);
  sim.miso_frame[62] = (uint8_t)(pcrc >> 8u);
  sim.miso_frame[63] = (uint8_t)(pcrc & 0xFFu);
  sim.miso_bit_idx = 0u;
  selftest_update_miso_pin(&sim);

  bool more_out = true;
  Sync2wUplinkMetaC poll_meta;
  if (!engine_poll_uplink(&veng, -1, &more_out, &poll_meta) ||
      veng.rx_count != 4u || memcmp(veng.rx_ring, "PONG", 4u) != 0 ||
      more_out || !veng.connected) {
    fprintf(stderr, "SELF-TEST FAIL: closed-loop engine_poll_uplink v2 data frame failed\n");
    return 1;
  }

  /* Simulate remote UART1_QUIET_HIZ (0xFF on MISO): drops connected at SYNC2W_MAX_BAD_FRAMES */
  memset(sim.miso_frame, 0xFF, sizeof(sim.miso_frame));
  for (uint32_t k = 0u; k < SYNC2W_MAX_BAD_FRAMES; ++k) {
    sim.miso_bit_idx = 0u;
    selftest_update_miso_pin(&sim);
    (void)engine_poll_uplink(&veng, -1, &more_out, &poll_meta);
  }
  if (veng.connected) {
    fprintf(stderr, "SELF-TEST FAIL: 24 consecutive 0xFF frames did not trigger disconnect\n");
    return 1;
  }

  /* 6e. Closed-loop engine_send_dl_chunk tolerates online RX_FULL (>10 frames) without dropping */
  veng.connected = true;
  veng.next_dl_seq = 0x11u;
  sim.expected_dl_ack_seq = 0x11u;
  sim.rx_full_Countdown = 40u; /* > 2*max_retries (16) online RX_FULL pulses before ACK */
  const uint8_t dl_cmd[] = "PING\n";
  if (!engine_send_dl_chunk(&veng, -1, dl_cmd, 5u, 8) ||
      !veng.connected || !veng.last_chunk_saw_peer || veng.next_dl_seq != 0x12u) {
    fprintf(stderr, "SELF-TEST FAIL: online RX_FULL backpressure broke engine_send_dl_chunk\n");
    return 1;
  }

  printf("sync2w_fast: SELF-TEST PASS\n");
  return 0;
}

static bool parse_long_strict(const char* arg, long min_v, long max_v, long* out_v) {
  if (!arg || !*arg || !out_v) {
    return false;
  }
  char* endp = NULL;
  errno = 0;
  long v = strtol(arg, &endp, 10);
  if (errno != 0 || endp == arg || *endp != '\0' || v < min_v || v > max_v) {
    return false;
  }
  *out_v = v;
  return true;
}

static void print_usage(const char* prog) {
  fprintf(stderr,
          "Usage: %s [options]\n"
          "  --pty PATH               PTY symlink path (default: /run/ttySCOUT0)\n"
          "  --clk-pin N              BCM pin for CLK/PWM -> C5 GPIO6 (default: 7)\n"
          "  --miso-pin N             BCM pin for MISO <- C5 GPIO7 (default: 22)\n"
          "  --gpiomem PATH           GPIO mmap device (default: /dev/gpiomem)\n"
          "  --half-period-ns N       SPI clock half-period ns (300..20000, default: 1500)\n"
          "  --idle-sleep-ms N        Idle poll sleep ms (0..100, default: 2)\n"
          "  --idle-sleep-us N        Idle poll sleep us (0..100000, overrides ms)\n"
          "  --stats-interval N       Stats log interval sec (0..3600, default: 10)\n"
          "  --unload-rfu             Attempt unbind/rmmod rpi-fw-uart before re-check\n"
          "  --enforce-ext-usb-zero   Write 0 to ext_usb_gpio_fun if non-zero\n"
          "  --allow-gnss-pins        Allow BCM14/15 on custom boards\n"
          "  --check-only             Run pre-flight guards only and exit 0 if safe\n"
          "  --self-test              Run offline codec & guard self-test\n",
          prog);
}

int main(int argc, char** argv) {
  const char* pty_path = "/run/ttySCOUT0";
  const char* gpiomem_path = "/dev/gpiomem";
  int clk_pin = DEFAULT_CLK_PIN;
  int miso_pin = DEFAULT_MISO_PIN;
  uint32_t half_period_ns = 1500u; /* 333 kHz -> ~20-30 KB/s with >15tau RC margin */
  uint32_t idle_sleep_us = 2000u;
  uint32_t stats_interval_s = 10u;
  int unload_rfu = 0;
  int enforce_ext_usb_zero = 0;
  int allow_gnss_pins = 0;
  int check_only = 0;

  for (int i = 1; i < argc; ++i) {
    long parsed = 0;
    if (strcmp(argv[i], "--self-test") == 0) {
      return run_self_test();
    } else if (strcmp(argv[i], "--pty") == 0 && i + 1 < argc) {
      pty_path = argv[++i];
    } else if (strcmp(argv[i], "--gpiomem") == 0 && i + 1 < argc) {
      gpiomem_path = argv[++i];
    } else if (strcmp(argv[i], "--clk-pin") == 0 && i + 1 < argc) {
      if (!parse_long_strict(argv[++i], 0, 27, &parsed)) {
        fprintf(stderr, "sync2w_fast: invalid --clk-pin (expected integer 0..27)\n");
        return 2;
      }
      clk_pin = (int)parsed;
    } else if (strcmp(argv[i], "--miso-pin") == 0 && i + 1 < argc) {
      if (!parse_long_strict(argv[++i], 0, 27, &parsed)) {
        fprintf(stderr, "sync2w_fast: invalid --miso-pin (expected integer 0..27)\n");
        return 2;
      }
      miso_pin = (int)parsed;
    } else if (strcmp(argv[i], "--half-period-ns") == 0 && i + 1 < argc) {
      if (!parse_long_strict(argv[++i], 300, 20000, &parsed)) {
        fprintf(stderr, "sync2w_fast: invalid --half-period-ns (expected 300..20000)\n");
        return 2;
      }
      half_period_ns = (uint32_t)parsed;
    } else if (strcmp(argv[i], "--idle-sleep-ms") == 0 && i + 1 < argc) {
      if (!parse_long_strict(argv[++i], 0, 100, &parsed)) {
        fprintf(stderr, "sync2w_fast: invalid --idle-sleep-ms (expected 0..100)\n");
        return 2;
      }
      idle_sleep_us = (uint32_t)(parsed * 1000L);
    } else if (strcmp(argv[i], "--idle-sleep-us") == 0 && i + 1 < argc) {
      if (!parse_long_strict(argv[++i], 0, 100000, &parsed)) {
        fprintf(stderr, "sync2w_fast: invalid --idle-sleep-us (expected 0..100000)\n");
        return 2;
      }
      idle_sleep_us = (uint32_t)parsed;
    } else if (strcmp(argv[i], "--stats-interval") == 0 && i + 1 < argc) {
      if (!parse_long_strict(argv[++i], 0, 3600, &parsed)) {
        fprintf(stderr, "sync2w_fast: invalid --stats-interval (expected 0..3600)\n");
        return 2;
      }
      stats_interval_s = (uint32_t)parsed;
    } else if (strcmp(argv[i], "--unload-rfu") == 0) {
      unload_rfu = 1;
    } else if (strcmp(argv[i], "--enforce-ext-usb-zero") == 0) {
      enforce_ext_usb_zero = 1;
    } else if (strcmp(argv[i], "--allow-gnss-pins") == 0) {
      allow_gnss_pins = 1;
    } else if (strcmp(argv[i], "--check-only") == 0) {
      check_only = 1;
    } else {
      print_usage(argv[0]);
      return 2;
    }
  }

  char err[512];
  if (sync2w_check_guards(clk_pin, miso_pin, unload_rfu, enforce_ext_usb_zero,
                          allow_gnss_pins, NULL, err, sizeof(err)) != 0) {
    fprintf(stderr, "sync2w_fast: %s\n", err);
    return 1;
  }

  if (check_only) {
    printf("sync2w_fast: pre-flight guards PASS (clk=BCM%d miso=BCM%d BCM23=INPUT-protected)\n",
           clk_pin, miso_pin);
    return 0;
  }

  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);
  signal(SIGPIPE, SIG_IGN);

  GpioMemCtx gpio;
  if (gpiomem_open(&gpio, gpiomem_path, clk_pin, miso_pin, half_period_ns) != 0) {
    return 1;
  }

  Sync2wEngineC eng;
  memset(&eng, 0, sizeof(eng));
  eng.gpio = &gpio;

  if (!engine_handshake(&eng, true)) {
    fprintf(stderr, "sync2w_fast: SYNC-2W handshake with ESP32-C5 failed\n");
    engine_send_exit(&eng);
    gpiomem_close(&gpio);
    return 2;
  }

  PtyBridgeC pty;
  if (pty_open_bridge(&pty, pty_path) != 0) {
    engine_send_exit(&eng);
    gpiomem_close(&gpio);
    return 3;
  }

  fprintf(stderr,
          "sync2w_fast: ready %s -> %s (backend=c-mmap half_period=%uns clk=BCM%d miso=BCM%d)\n",
          pty.symlink_path, pty.slave_path, half_period_ns, clk_pin, miso_pin);

  uint64_t last_stats_ns = now_ns();
  uint64_t last_rx_bytes = 0;
  uint32_t idle_streak = 0u;

  while (!g_stop_requested) {
    bool active = false;
    engine_flush_pty(&eng, pty.master_fd);

    if (!eng.connected) {
      if (!engine_handshake(&eng, true)) {
        sleep_ms(50u);
        continue;
      }
      idle_streak = 0u;
    }

    /* 1. Host -> C5 downlink (consume confirmed chunks in-place; never replay confirmed prefix) */
    struct pollfd pfd;
    pfd.fd = pty.master_fd;
    pfd.events = POLLIN;
    pfd.revents = 0;
    if (eng.tx_pending_len < TX_PENDING_CAP && poll(&pfd, 1, 0) > 0 && (pfd.revents & POLLIN)) {
      size_t room = TX_PENDING_CAP - eng.tx_pending_len;
      if (room > 256u) {
        room = 256u;
      }
      ssize_t rn = read(pty.master_fd, eng.tx_pending + eng.tx_pending_len, room);
      if (rn > 0) {
        eng.tx_pending_len += (size_t)rn;
      }
    }

    if (eng.tx_pending_len > 0u) {
      active = true;
      idle_streak = 0u;
      size_t batch = (eng.tx_pending_len > 256u) ? 256u : eng.tx_pending_len;
      bool saw_peer = false;
      size_t sent = engine_send_dl_progress(&eng, pty.master_fd, eng.tx_pending, batch, &saw_peer);
      if (sent > 0u) {
        memmove(eng.tx_pending, eng.tx_pending + sent, eng.tx_pending_len - sent);
        eng.tx_pending_len -= sent;
      }
      if (sent < batch && !saw_peer) {
        /* Zero valid SYNC-2W frames seen -> C5 genuinely fell back to UART1_QUIET_HIZ */
        eng.connected = false;
        if (engine_handshake(&eng, true) && eng.tx_pending_len > 0u) {
          size_t rem = (eng.tx_pending_len > 256u) ? 256u : eng.tx_pending_len;
          bool saw_peer2 = false;
          size_t sent2 = engine_send_dl_progress(&eng, pty.master_fd, eng.tx_pending, rem, &saw_peer2);
          if (sent2 > 0u) {
            memmove(eng.tx_pending, eng.tx_pending + sent2, eng.tx_pending_len - sent2);
            eng.tx_pending_len -= sent2;
          }
          if (sent2 < rem && !saw_peer2) {
            eng.connected = false;
            continue;
          }
        } else {
          continue;
        }
      }
    }

    /* 2. C5 -> Host uplink burst drain */
    for (int burst = 0; burst < 32 && eng.connected && !g_stop_requested; ++burst) {
      bool more = false;
      Sync2wUplinkMetaC meta;
      if (engine_poll_uplink(&eng, pty.master_fd, &more, &meta)) {
        active = true;
        idle_streak = 0u;
      }
      if (!more) {
        break;
      }
    }

    if (!active && idle_sleep_us > 0u) {
      idle_streak++;
      /* Adaptive idle backoff via poll(): instant wakeup on host PTY TX, <2.5% CPU when idle */
      int wait_ms = (int)(idle_sleep_us / 1000u);
      if (idle_streak >= 6u && wait_ms < 20) {
        wait_ms = 20;
      } else if (idle_streak >= 2u && wait_ms < 6) {
        wait_ms = 6;
      }
      if (wait_ms > 0) {
        pfd.fd = pty.master_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        (void)poll(&pfd, 1, wait_ms);
      } else {
        sleep_us(idle_sleep_us);
      }
    }

    if (stats_interval_s > 0u) {
      uint64_t now = now_ns();
      if (now - last_stats_ns >= (uint64_t)stats_interval_s * 1000000000ULL) {
        double dt = (double)(now - last_stats_ns) / 1e9;
        double rate = (double)(eng.stats.rx_bytes - last_rx_bytes) / dt;
        fprintf(stderr,
                "sync2w_fast: stats rx=%lluB (%.1f B/s) tx=%lluB frames=%llu empty=%llu "
                "crc_retry=%llu dl_ok=%llu dl_rst=%llu preempt=%llu handshakes=%llu\n",
                (unsigned long long)eng.stats.rx_bytes,
                rate,
                (unsigned long long)eng.stats.tx_bytes,
                (unsigned long long)eng.stats.uplink_data_frames,
                (unsigned long long)eng.stats.uplink_empty_fast,
                (unsigned long long)eng.stats.uplink_crc_retries,
                (unsigned long long)eng.stats.downlink_frames_ok,
                (unsigned long long)eng.stats.downlink_restarts,
                (unsigned long long)eng.stats.preempt_recoveries,
                (unsigned long long)eng.stats.handshakes);
        last_rx_bytes = eng.stats.rx_bytes;
        last_stats_ns = now;
      }
    }
  }

  uint64_t end_ns = now_ns();
  double final_dt = (end_ns > last_stats_ns) ? ((double)(end_ns - last_stats_ns) / 1e9) : 0.001;
  double final_rate = (double)(eng.stats.rx_bytes - last_rx_bytes) / final_dt;
  fprintf(stderr,
          "sync2w_fast: stats rx=%lluB (%.1f B/s) tx=%lluB frames=%llu empty=%llu "
          "crc_retry=%llu dl_ok=%llu dl_rst=%llu preempt=%llu handshakes=%llu\n",
          (unsigned long long)eng.stats.rx_bytes,
          final_rate,
          (unsigned long long)eng.stats.tx_bytes,
          (unsigned long long)eng.stats.uplink_data_frames,
          (unsigned long long)eng.stats.uplink_empty_fast,
          (unsigned long long)eng.stats.uplink_crc_retries,
          (unsigned long long)eng.stats.downlink_frames_ok,
          (unsigned long long)eng.stats.downlink_restarts,
          (unsigned long long)eng.stats.preempt_recoveries,
          (unsigned long long)eng.stats.handshakes);
  fprintf(stderr, "sync2w_fast: exiting SYNC-2W cleanly...\n");
  engine_send_exit(&eng);
  pty_close_bridge(&pty);
  gpiomem_close(&gpio);
  return 0;
}

#endif /* !SYNC2W_SHARED_LIB */
