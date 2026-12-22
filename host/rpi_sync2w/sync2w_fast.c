// SPDX-License-Identifier: MIT
/*
 * sync2w_fast.c — Single-file zero-dependency C accelerator for SYNC-2W v3 (/run/ttySCOUT0).
 * Build binary: cc -O2 -Wall -Wextra -Werror sync2w_fast.c -o sync2w_fast
 * Build shlib:  cc -O2 -Wall -Wextra -Werror -DSYNC2W_SHARED_LIB -shared -fPIC sync2w_fast.c -o libsync2w_fast.so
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
#ifdef __linux__
#include <sched.h>
#endif

#define SYNC2W_PROTO_VER             3u
#define SYNC2W_UPLINK_MAGIC          0xA5u
#define SYNC2W_EMPTY_MAGIC           0x00u
#define SYNC2W_DOWNLINK_MAGIC        0x5Au
#define SYNC2W_MIN_UPLINK_BYTES      7u
#define SYNC2W_FRAME_BYTES           64u
#define SYNC2W_MAX_TX_PAYLOAD        57u
#define SYNC2W_MAX_DL_PAYLOAD        64u
#define SYNC2W_MAX_DL_FRAME_BYTES    69u
#define SYNC2W_FLAG_MORE_TX          0x01u
#define SYNC2W_FLAG_RX_FULL          0x02u
#define SYNC2W_FLAG_DL_ERR           0x04u
#define SYNC2W_FLAG_DL_DUP           0x08u

#define SYNC2W_PRE_CTRL_LOW_US       12u
#define SYNC2W_PREEMPT_CLK_WARN      48u
#define SYNC2W_ACK_TARGET_US         95u
#define SYNC2W_ACK_SAFE_MIN          80u
#define SYNC2W_ACK_SAFE_MAX          230u
#define SYNC2W_ACK_DATA_GAP_US       20u
#define SYNC2W_ACK_GAP_SAFE_MIN      14u
#define SYNC2W_ACK_GAP_SAFE_MAX      235u
#define SYNC2W_ACK_POST_LOW_US       25u
#define SYNC2W_COMMIT_TARGET_US      180u
#define SYNC2W_COMMIT_SAFE_MIN       165u
#define SYNC2W_COMMIT_SAFE_MAX       330u
#define SYNC2W_COMMIT_POST_LOW_US    25u
#define SYNC2W_ENTER_DL_TARGET_US    460u
#define SYNC2W_ENTER_DL_SAFE_MIN     390u
#define SYNC2W_ENTER_DL_SAFE_MAX     640u
#define SYNC2W_ENTER_DL_POST_LOW_US  16u
#define SYNC2W_NAK_TARGET_US         1000u
#define SYNC2W_NAK_POST_LOW_US       28u
#define SYNC2W_DL_BIT0_TARGET_US     6u
#define SYNC2W_DL_BIT0_SAFE_MIN      3u
#define SYNC2W_DL_BIT0_SAFE_MAX      20u
#define SYNC2W_DL_BIT1_TARGET_US     34u
#define SYNC2W_DL_BIT1_SAFE_MIN      28u
#define SYNC2W_DL_BIT1_SAFE_MAX      110u
#define SYNC2W_DL_BIT_LOW_GAP_US     8u
#define SYNC2W_DL_EXITED_SUSPECT_US  145u
#define SYNC2W_DL_TX_CHUNK           32u
#define SYNC2W_EXIT_PULSE_COUNT      3u
#define SYNC2W_EXIT_TARGET_US        4500u
#define SYNC2W_EXIT_GAP_US           200u
#define SYNC2W_PREEMPT_RESYNC_US     2800u
#define SYNC2W_RESYNC_GUARD_LOW_US   2500u
#define SYNC2W_MAX_BAD_FRAMES        24u
#define SYNC2W_MAX_RX_FULL_WAITS     250u
#define SYNC2W_BURST_MAX_FRAMES      64
#define TX_PENDING_CAP               16384u
#define RX_RING_CAP                  65536u

#define GPIOMEM_MAP_BYTES            4096u
#define REG_GPFSEL0                  (0x00u / 4u)
#define REG_GPSET0                   (0x1Cu / 4u)
#define REG_GPCLR0                   (0x28u / 4u)
#define REG_GPLEV0                   (0x34u / 4u)
#define DEFAULT_CLK_PIN              7
#define DEFAULT_MISO_PIN             22
#define PROTECTED_RST_PIN            23 /* C-01: EXT #3 ALWAYS INPUT */
#define GNSS_TX_PIN                  14
#define GNSS_RX_PIN                  15

typedef struct {
  uint8_t magic, version, flags, tx_seq, rx_ack_seq, payload_len, is_empty_fast, crc_ok;
} Sync2wUplinkMetaC;

typedef struct {
  const char *dev_dir, *dt_root, *proc_modules, *rfu_driver_dir, *ext_usb_gpio_fun, *ext_5v_out;
} Sync2wGuardPaths;

typedef struct {
  int rfu_conflict, ext_usb_present, ext_usb_val, ext_5v_val;
  char reason[512];
} Sync2wGuardResult;

typedef struct {
  uint64_t rx_bytes, tx_bytes, uplink_data_frames, uplink_ack_frames, uplink_empty_fast;
  uint64_t uplink_crc_retries, uplink_dup_frames, downlink_frames_ok, downlink_restarts;
  uint64_t downlink_retries, preempt_recoveries, handshakes;
  uint64_t uni_rx_bytes, uni_rx_ns;
} Sync2wStats;

uint16_t sync2w_crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFu;
  if (!data) return crc;
  for (size_t i = 0; i < len; ++i) {
    uint8_t x = (uint8_t)((crc >> 8u) ^ data[i]);
    x ^= (uint8_t)(x >> 4u);
    crc = (uint16_t)((crc << 8u) ^ ((uint16_t)x << 12u) ^ ((uint16_t)x << 5u) ^ (uint16_t)x);
  }
  return crc;
}

size_t sync2w_encode_downlink(uint8_t dl_seq, const uint8_t* payload, size_t len,
                              uint8_t* out_buf, size_t out_cap) {
  if (!out_buf || len > SYNC2W_MAX_DL_PAYLOAD || (len > 0u && !payload) || out_cap < 5u + len) return 0u;
  out_buf[0] = SYNC2W_DOWNLINK_MAGIC;
  out_buf[1] = dl_seq;
  out_buf[2] = (uint8_t)len;
  if (len > 0u) memcpy(out_buf + 3, payload, len);
  uint16_t crc = sync2w_crc16_ccitt(out_buf, 3u + len);
  out_buf[3u + len] = (uint8_t)(crc >> 8u);
  out_buf[4u + len] = (uint8_t)(crc & 0xFFu);
  return 5u + len;
}

int sync2w_decode_uplink_len(const uint8_t* frame, size_t buf_len, Sync2wUplinkMetaC* out_meta) {
  if (!out_meta) return 0;
  memset(out_meta, 0, sizeof(*out_meta));
  if (!frame || buf_len == 0u) return 0;
  out_meta->magic = frame[0];
  if (frame[0] == SYNC2W_EMPTY_MAGIC) {
    out_meta->is_empty_fast = out_meta->crc_ok = 1u;
    return 1;
  }
  if (frame[0] != SYNC2W_UPLINK_MAGIC || buf_len < SYNC2W_MIN_UPLINK_BYTES) return 0;
  out_meta->version = (uint8_t)((frame[1] >> 4u) & 0x0Fu);
  out_meta->flags = (uint8_t)(frame[1] & 0x0Fu);
  out_meta->tx_seq = frame[2];
  out_meta->rx_ack_seq = frame[3];
  out_meta->payload_len = frame[4];
  if (out_meta->version != SYNC2W_PROTO_VER ||
      out_meta->payload_len > SYNC2W_MAX_TX_PAYLOAD) {
    return 0;
  }
  if (buf_len < (SYNC2W_MIN_UPLINK_BYTES + (size_t)out_meta->payload_len)) return 0;
  const size_t crc_off = 5u + (size_t)out_meta->payload_len;
  const uint16_t got = (uint16_t)(((uint16_t)frame[crc_off] << 8u) | (uint16_t)frame[crc_off + 1u]);
  if (got != sync2w_crc16_ccitt(frame, crc_off)) return 0;
  out_meta->crc_ok = 1u;
  return 1;
}

int sync2w_decode_uplink(const uint8_t frame[SYNC2W_FRAME_BYTES], Sync2wUplinkMetaC* out_meta) {
  return sync2w_decode_uplink_len(frame, SYNC2W_FRAME_BYTES, out_meta);
}

int sync2w_validate_pins(int clk_pin, int miso_pin, int allow_gnss_pins, char* err_buf, size_t err_cap) {
  const int pins[2] = {clk_pin, miso_pin};
  const char* names[2] = {"clk_pin", "miso_pin"};
  for (int i = 0; i < 2; ++i) {
    if (pins[i] < 0 || pins[i] > 27) {
      if (err_buf && err_cap) snprintf(err_buf, err_cap, "%s=%d out of range 0..27", names[i], pins[i]);
      return -1;
    }
    if (pins[i] == PROTECTED_RST_PIN) {
      if (err_buf && err_cap) snprintf(err_buf, err_cap, "C-01: %s=BCM23 is INPUT-only", names[i]);
      return -2;
    }
    if (!allow_gnss_pins && (pins[i] == GNSS_TX_PIN || pins[i] == GNSS_RX_PIN)) {
      if (err_buf && err_cap) snprintf(err_buf, err_cap, "%s=BCM%d collides with GNSS UART", names[i], pins[i]);
      return -3;
    }
  }
  if (clk_pin == miso_pin) {
    if (err_buf && err_cap) snprintf(err_buf, err_cap, "clk_pin and miso_pin must differ (BCM%d)", clk_pin);
    return -4;
  }
  return 0;
}

static int read_small_text_file(const char* path, char* buf, size_t cap) {
  if (!path || !buf || cap == 0u) return -1;
  int fd = open(path, O_RDONLY);
  if (fd < 0) return -1;
  ssize_t n = read(fd, buf, cap - 1u);
  close(fd);
  if (n < 0) return -1;
  for (ssize_t i = 0; i < n; ++i) if (buf[i] == '\0') buf[i] = ' ';
  buf[n] = '\0';
  return (int)n;
}

static int parse_strict_sysfs_uint(const char* path, int* out_val) {
  if (!path || !out_val) return -1;
  int fd = open(path, O_RDONLY);
  if (fd < 0) return -1;
  char buf[32];
  ssize_t rn = read(fd, buf, sizeof(buf));
  close(fd);
  if (rn <= 0 || rn >= (ssize_t)sizeof(buf)) return -1;
  for (ssize_t i = 0; i < rn; ++i) {
    if (buf[i] == '\0') return -1;
  }
  while (rn > 0 && (buf[rn - 1] == '\n' || buf[rn - 1] == '\r')) --rn;
  if (rn == 0) return -1;
  unsigned long acc = 0UL;
  for (ssize_t i = 0; i < rn; ++i) {
    if (buf[i] < '0' || buf[i] > '9') return -1;
    unsigned long digit = (unsigned long)(buf[i] - '0');
    if (acc > ((unsigned long)INT_MAX - digit) / 10UL) return -1;
    acc = acc * 10UL + digit;
  }
  *out_val = (int)acc;
  return 0;
}

static bool contains_ci(const char* hay, const char* needle) {
  if (!hay || !needle || !*needle) return false;
  const size_t nlen = strlen(needle);
  for (const char* p = hay; *p; ++p) {
    size_t k = 0;
    while (k < nlen && p[k]) {
      char a = (p[k] >= 'A' && p[k] <= 'Z') ? (char)(p[k] + 32) : p[k];
      char b = (needle[k] >= 'A' && needle[k] <= 'Z') ? (char)(needle[k] + 32) : needle[k];
      if (a != b) break;
      ++k;
    }
    if (k == nlen) return true;
  }
  return false;
}

static bool is_rfu_bound_entry(const char* dir_path, const char* name) {
  if (!dir_path || !name || name[0] == '.' || !strcmp(name, "bind") ||
      !strcmp(name, "unbind") || !strcmp(name, "uevent") || !strcmp(name, "module")) return false;
  char p[PATH_MAX];
  int n = snprintf(p, sizeof(p), "%s/%s", dir_path, name);
  struct stat st;
  return n > 0 && (size_t)n < sizeof(p) && lstat(p, &st) == 0 && (S_ISLNK(st.st_mode) || S_ISDIR(st.st_mode));
}

static int scan_dt_tree_for_rfu(const char* dir_path, int depth, char* hit_buf, size_t hit_cap) {
  if (!dir_path || depth > 8) return 0;
  DIR* d = opendir(dir_path);
  if (!d) return 0;
  int found = 0;
  struct dirent* ent;
  while ((ent = readdir(d)) != NULL) {
    if (!strcmp(ent->d_name, ".") || !strcmp(ent->d_name, "..")) continue;
    char child[PATH_MAX], sub[PATH_MAX], txt[256];
    int cn = snprintf(child, sizeof(child), "%s/%s", dir_path, ent->d_name);
    struct stat st;
    if (cn <= 0 || (size_t)cn >= sizeof(child) || lstat(child, &st) != 0 || !S_ISDIR(st.st_mode)) continue;
    bool matched = contains_ci(ent->d_name, "rpi-fw-uart") || contains_ci(ent->d_name, "fw-uart") ||
                   contains_ci(ent->d_name, "fw_uart");
    if (!matched) {
      int pn = snprintf(sub, sizeof(sub), "%s/compatible", child);
      if (pn > 0 && (size_t)pn < sizeof(sub) && read_small_text_file(sub, txt, sizeof(txt)) > 0)
        matched = contains_ci(txt, "rpi-fw-uart") || contains_ci(txt, "firmware-uart");
    }
    if (matched) {
      int sn = snprintf(sub, sizeof(sub), "%s/status", child);
      bool dis = sn > 0 && (size_t)sn < sizeof(sub) &&
                 read_small_text_file(sub, txt, sizeof(txt)) > 0 && contains_ci(txt, "disabled");
      if (!dis) {
        found = 1;
        if (hit_buf && hit_cap) snprintf(hit_buf, hit_cap, "dt:%.*s", (hit_cap > 4u) ? (int)(hit_cap - 4u) : 0, child);
        break;
      }
    }
    if (scan_dt_tree_for_rfu(child, depth + 1, hit_buf, hit_cap)) { found = 1; break; }
  }
  closedir(d);
  return found;
}

static void scan_guards_internal(const Sync2wGuardPaths* paths, Sync2wGuardResult* res) {
  memset(res, 0, sizeof(*res));
  res->ext_usb_val = res->ext_5v_val = -1;
  if (paths->dev_dir) {
    DIR* d = opendir(paths->dev_dir);
    if (d) {
      struct dirent* ent;
      while ((ent = readdir(d)) != NULL) {
        if (strncmp(ent->d_name, "ttyRFU", 6) == 0) {
          res->rfu_conflict = 1;
          snprintf(res->reason, sizeof(res->reason), "dev:%s/%s", paths->dev_dir, ent->d_name);
          break;
        }
      }
      closedir(d);
    }
  }
  if (!res->rfu_conflict && paths->dt_root && scan_dt_tree_for_rfu(paths->dt_root, 0, res->reason, sizeof(res->reason)))
    res->rfu_conflict = 1;
  if (!res->rfu_conflict && paths->proc_modules) {
    FILE* fp = fopen(paths->proc_modules, "r");
    if (fp) {
      bool at_bol = true;
      char line[256];
      while (fgets(line, sizeof(line), fp)) {
        if (at_bol && (!strncmp(line, "rpi_fw_uart", 11) || !strncmp(line, "rpi-fw-uart", 11))) {
          char sep = line[11];
          if (sep == ' ' || sep == '\t' || sep == '\n' || sep == '\r' || sep == '\0') {
            res->rfu_conflict = 1;
            snprintf(res->reason, sizeof(res->reason), "module:%.11s", line);
            break;
          }
        }
        at_bol = (strchr(line, '\n') != NULL);
      }
      fclose(fp);
    }
  }
  if (!res->rfu_conflict && paths->rfu_driver_dir) {
    DIR* d = opendir(paths->rfu_driver_dir);
    if (d) {
      struct dirent* ent;
      while ((ent = readdir(d)) != NULL) {
        if (is_rfu_bound_entry(paths->rfu_driver_dir, ent->d_name)) {
          res->rfu_conflict = 1;
          snprintf(res->reason, sizeof(res->reason), "driver:%s", ent->d_name);
          break;
        }
      }
      closedir(d);
    }
  }
  struct stat est;
  if (paths->ext_usb_gpio_fun && lstat(paths->ext_usb_gpio_fun, &est) == 0) {
    res->ext_usb_present = 1;
    if (parse_strict_sysfs_uint(paths->ext_usb_gpio_fun, &res->ext_usb_val) != 0) res->ext_usb_val = -1;
  }
  if (paths->ext_5v_out) {
    if (parse_strict_sysfs_uint(paths->ext_5v_out, &res->ext_5v_val) != 0) res->ext_5v_val = -1;
  }
}

static void attempt_unload_rfu_c(const Sync2wGuardPaths* paths) {
  if (paths->rfu_driver_dir) {
    char unbind_path[PATH_MAX];
    int un = snprintf(unbind_path, sizeof(unbind_path), "%s/unbind", paths->rfu_driver_dir);
    DIR* d = (un > 0 && (size_t)un < sizeof(unbind_path)) ? opendir(paths->rfu_driver_dir) : NULL;
    if (d) {
      struct dirent* ent;
      while ((ent = readdir(d)) != NULL) {
        if (!is_rfu_bound_entry(paths->rfu_driver_dir, ent->d_name)) continue;
        int fd = open(unbind_path, O_WRONLY);
        if (fd >= 0) { ssize_t wr = write(fd, ent->d_name, strlen(ent->d_name)); (void)wr; close(fd); }
      }
      closedir(d);
    }
  }
  pid_t pid = fork();
  if (pid == 0) {
    int nfd = open("/dev/null", O_RDWR);
    if (nfd >= 0) { dup2(nfd, STDOUT_FILENO); dup2(nfd, STDERR_FILENO); close(nfd); }
    char* const argv[] = {"rmmod", "rpi_fw_uart", NULL};
    execvp("rmmod", argv);
    _exit(127);
  } else if (pid > 0) {
    int status = 0;
    (void)waitpid(pid, &status, 0);
  }
}

int sync2w_check_guards(int clk_pin, int miso_pin, int unload_rfu, int enforce_ext_usb_zero,
                        int allow_gnss_pins, const Sync2wGuardPaths* custom_paths,
                        char* err_buf, size_t err_cap) {
  int pin_rc = sync2w_validate_pins(clk_pin, miso_pin, allow_gnss_pins, err_buf, err_cap);
  if (pin_rc != 0) return pin_rc;
  Sync2wGuardPaths defaults = {
      "/dev", "/proc/device-tree", "/proc/modules", "/sys/bus/platform/drivers/rpi-fw-uart",
      "/sys/class/leds/ext_usb_gpio_fun/brightness", "/sys/class/leds/ext_5v_out/brightness",
  };
  const Sync2wGuardPaths* p = custom_paths ? custom_paths : &defaults;
  Sync2wGuardResult res;
  scan_guards_internal(p, &res);
  if (res.rfu_conflict) {
    if (!unload_rfu) {
      if (err_buf && err_cap) snprintf(err_buf, err_cap, "BLOCKED: rpi-fw-uart conflict (%s)", res.reason);
      return -10;
    }
    attempt_unload_rfu_c(p);
    scan_guards_internal(p, &res);
    if (res.rfu_conflict) {
      if (err_buf && err_cap) snprintf(err_buf, err_cap, "BLOCKED: --unload-rfu failed (%s)", res.reason);
      return -11;
    }
  }
  if (res.ext_usb_present && res.ext_usb_val != 0) {
    if (enforce_ext_usb_zero && p->ext_usb_gpio_fun) {
      int fd = open(p->ext_usb_gpio_fun, O_WRONLY);
      if (fd >= 0) { ssize_t wr = write(fd, "0\n", 2); (void)wr; close(fd); }
      scan_guards_internal(p, &res);
    }
    if (res.ext_usb_val != 0) {
      if (err_buf && err_cap) snprintf(err_buf, err_cap, "BLOCKED (C-01): ext_usb_gpio_fun invalid/non-zero");
      return -12;
    }
  }
  return 0;
}

static inline uint32_t get_pin_fsel(volatile uint32_t* regs, int pin) {
  return (regs[REG_GPFSEL0 + (uint32_t)(pin / 10)] >> (uint32_t)((pin % 10) * 3)) & 7u;
}

static inline void set_pin_fsel(volatile uint32_t* regs, int pin, uint32_t mode) {
  const uint32_t r = REG_GPFSEL0 + (uint32_t)(pin / 10), s = (uint32_t)((pin % 10) * 3);
  regs[r] = (regs[r] & ~(7u << s)) | ((mode & 7u) << s);
}

int sync2w_gpiomem_setup_buffer(volatile uint32_t* regs, int clk_pin, int miso_pin, int* out_bcm23_corrected) {
  if (!regs) return -1;
  if (sync2w_validate_pins(clk_pin, miso_pin, 1, NULL, 0) != 0) return -2;
  if (out_bcm23_corrected) *out_bcm23_corrected = 0;
  if (get_pin_fsel(regs, PROTECTED_RST_PIN) != 0u) {
    set_pin_fsel(regs, PROTECTED_RST_PIN, 0u);
    if (out_bcm23_corrected) *out_bcm23_corrected = 1;
  }
  set_pin_fsel(regs, miso_pin, 0u);
  regs[REG_GPSET0] = (1u << (uint32_t)clk_pin);
  set_pin_fsel(regs, clk_pin, 1u);
  return 0;
}

#ifndef SYNC2W_SHARED_LIB

static volatile sig_atomic_t g_stop_requested = 0;
static void on_signal(int sig) { (void)sig; g_stop_requested = 1; }

static inline uint64_t now_ns(void) {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static inline uint64_t busy_wait_until_ns(uint64_t target_ns) {
  uint64_t t = now_ns();
  while (t < target_ns) t = now_ns();
  return t;
}

static void sleep_us(uint32_t us) {
  struct timespec ts = {(time_t)(us / 1000000u), (long)((us % 1000000u) * 1000u)};
  nanosleep(&ts, NULL);
}

static void sleep_ms(uint32_t ms) { sleep_us(ms * 1000u); }

#ifdef __linux__
static void apply_linux_tuning(int cpu_arg, int rt_prio) {
  if (cpu_arg != -1) {
    int target = cpu_arg;
    if (target < 0) {
      long n = sysconf(_SC_NPROCESSORS_ONLN);
      if (n <= 0) n = sysconf(_SC_NPROCESSORS_CONF);
      target = (n > 1) ? (int)(n - 1) : 0;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    if (target >= 0 && target < CPU_SETSIZE) CPU_SET(target, &set);
    if (target < 0 || target >= CPU_SETSIZE || sched_setaffinity(0, sizeof(set), &set) != 0) {
      if (cpu_arg >= 0) {
        fprintf(stderr, "sync2w_fast: warn: sched_setaffinity(cpu=%d) failed (%s), keeping default affinity\n",
                cpu_arg, strerror(errno));
      } else if (sched_getaffinity(0, sizeof(set), &set) == 0) {
        for (int c = CPU_SETSIZE - 1; c >= 0; --c) {
          if (CPU_ISSET(c, &set)) {
            cpu_set_t one;
            CPU_ZERO(&one);
            CPU_SET(c, &one);
            (void)sched_setaffinity(0, sizeof(one), &one);
            break;
          }
        }
      }
    }
  }
  if (rt_prio > 0) {
    struct sched_param sp = {0};
    sp.sched_priority = rt_prio;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0)
      fprintf(stderr, "sync2w_fast: SCHED_FIFO prio=%d unavailable (%s), keeping SCHED_OTHER\n", rt_prio, strerror(errno));
  }
}
#else
static void apply_linux_tuning(int cpu_arg, int rt_prio) { (void)cpu_arg; (void)rt_prio; }
#endif

typedef struct {
  int fd, clk_pin, miso_pin, bcm23_corrected;
  volatile uint32_t* regs;
  uint32_t clk_mask, miso_mask, half_period_ns;
  bool clk_low;
  uint64_t last_edge_ns, last_fall_ns;
  uint64_t (*now_hook_ns)(void* ctx);
  void (*wait_hook_ns)(void* ctx, uint64_t target_ns);
  void (*edge_hook)(void* ctx, bool high, uint64_t ts_ns);
  void* hook_ctx;
} GpioMemCtx;

static int gpiomem_open(GpioMemCtx* g, const char* path, int clk_pin, int miso_pin, uint32_t half_ns) {
  if (!g || !path || clk_pin < 0 || clk_pin > 27 || miso_pin < 0 || miso_pin > 27) {
    fprintf(stderr, "sync2w_fast: invalid gpiomem pin range (clk=%d miso=%d)\n", clk_pin, miso_pin);
    return -1;
  }
  memset(g, 0, sizeof(*g));
  g->fd = -1;
  g->clk_pin = clk_pin;
  g->miso_pin = miso_pin;
  g->clk_mask = (1u << (uint32_t)clk_pin);
  g->miso_mask = (1u << (uint32_t)miso_pin);
  g->half_period_ns = half_ns;
  int flags = O_RDWR;
#ifdef O_SYNC
  flags |= O_SYNC;
#endif
  g->fd = open(path, flags);
  if (g->fd < 0) { fprintf(stderr, "sync2w_fast: open(%s) failed: %s\n", path, strerror(errno)); return -1; }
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
  if (g->bcm23_corrected) fprintf(stderr, "sync2w_fast: WARNING corrected BCM23 back to INPUT (C-01)\n");
  return 0;
}

static void gpiomem_close(GpioMemCtx* g) {
  if (g->regs) {
    set_pin_fsel(g->regs, g->clk_pin, 0u);
    set_pin_fsel(g->regs, PROTECTED_RST_PIN, 0u);
    munmap((void*)g->regs, GPIOMEM_MAP_BYTES);
    g->regs = NULL;
  }
  if (g->fd >= 0) { close(g->fd); g->fd = -1; }
}

static inline uint64_t gpio_now_ns(const GpioMemCtx* g) {
  return __builtin_expect(g->now_hook_ns != NULL, 0) ? g->now_hook_ns(g->hook_ctx) : now_ns();
}

static inline uint64_t gpio_wait_until_ns(GpioMemCtx* g, uint64_t target_ns) {
  if (__builtin_expect(g->wait_hook_ns != NULL, 0)) { g->wait_hook_ns(g->hook_ctx, target_ns); return gpio_now_ns(g); }
  return busy_wait_until_ns(target_ns);
}

static inline void gpio_set_clk(GpioMemCtx* g, bool high) {
  g->regs[high ? REG_GPSET0 : REG_GPCLR0] = g->clk_mask;
  uint64_t ts = gpio_now_ns(g);
  g->last_edge_ns = ts;
  if (!high) { g->last_fall_ns = ts; g->clk_low = true; } else { g->clk_low = false; }
  if (__builtin_expect(g->edge_hook != NULL, 0)) g->edge_hook(g->hook_ctx, high, ts);
}

static inline void gpio_ensure_pre_ctrl_low(GpioMemCtx* g) {
  if (!g->clk_low) gpio_set_clk(g, false);
  if (g->last_fall_ns > 0ULL) {
    (void)gpio_wait_until_ns(g, g->last_fall_ns + (uint64_t)SYNC2W_PRE_CTRL_LOW_US * 1000ULL);
  }
}

static inline uint32_t gpio_emit_raw_pulse_us(GpioMemCtx* g, uint32_t high_us, uint32_t low_gap_us) {
  uint64_t t_pre_rise = gpio_now_ns(g);
  gpio_set_clk(g, true);
  (void)gpio_wait_until_ns(g, g->last_edge_ns + (uint64_t)high_us * 1000ULL);
  gpio_set_clk(g, false);
  uint64_t t_fall = g->last_fall_ns;
  uint32_t actual_us = (t_fall >= t_pre_rise) ? (uint32_t)((t_fall - t_pre_rise) / 1000ULL) : 0u;
  if (low_gap_us > 0u) (void)gpio_wait_until_ns(g, t_fall + (uint64_t)low_gap_us * 1000ULL);
  return actual_us;
}

static inline uint32_t gpio_emit_ctrl_pulse_us(GpioMemCtx* g, uint32_t high_us, uint32_t low_gap_us) {
  gpio_ensure_pre_ctrl_low(g);
  return gpio_emit_raw_pulse_us(g, high_us, low_gap_us);
}

static inline uint8_t gpio_clock_read_byte(GpioMemCtx* g, uint32_t* out_max_high_us) {
  const uint32_t miso_mask = g->miso_mask;
  const uint64_t half_ns = g->half_period_ns;
  volatile uint32_t* regs = g->regs;
  uint32_t max_high_us = 0u;
  uint8_t val = 0u;
  for (int b = 0; b < 8; ++b) {
    uint64_t t_rise = gpio_now_ns(g);
    gpio_set_clk(g, true);
    (void)gpio_wait_until_ns(g, g->last_edge_ns + half_ns);
    uint8_t bit = (regs[REG_GPLEV0] & miso_mask) ? 1u : 0u;
    gpio_set_clk(g, false);
    uint64_t t_fall = g->last_fall_ns;
    uint32_t high_us = (t_fall >= t_rise) ? (uint32_t)((t_fall - t_rise) / 1000ULL) : 0u;
    if (high_us > max_high_us) max_high_us = high_us;
    val = (uint8_t)((val << 1u) | bit);
    (void)gpio_wait_until_ns(g, t_fall + half_ns);
  }
  if (out_max_high_us) *out_max_high_us = max_high_us;
  return val;
}

static bool gpio_bitbang_uart_tx(GpioMemCtx* g, const uint8_t* data, size_t len, uint32_t baud) {
  const uint64_t bit_ns = (1000000000ULL + baud / 2u) / baud, max_jitter_ns = bit_ns / 2u;
  gpio_set_clk(g, true);
  busy_wait_until_ns(now_ns() + 2000000ULL);
  for (size_t i = 0; i < len; ++i) {
    uint8_t byte = data[i];
    uint64_t t_next = now_ns() + bit_ns;
    gpio_set_clk(g, false);
    if ((busy_wait_until_ns(t_next) - t_next) > max_jitter_ns) { gpio_set_clk(g, true); return false; }
    for (int b = 0; b < 8; ++b) {
      gpio_set_clk(g, ((byte >> b) & 1u) != 0u);
      t_next += bit_ns;
      if ((busy_wait_until_ns(t_next) - t_next) > max_jitter_ns) { gpio_set_clk(g, true); return false; }
    }
    gpio_set_clk(g, true);
    t_next += bit_ns;
    busy_wait_until_ns(t_next);
  }
  return true;
}

typedef struct {
  GpioMemCtx* gpio;
  Sync2wStats stats;
  uint8_t next_dl_seq, last_tx_seq;
  bool has_last_tx_seq, last_chunk_saw_peer, connected;
  uint32_t consecutive_bad_frames;
  uint8_t rx_ring[RX_RING_CAP];
  size_t rx_head, rx_tail, rx_count, tx_pending_len;
  uint64_t pty_rx_dropped;
  uint8_t tx_pending[TX_PENDING_CAP];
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
  while (eng->rx_count > 0u && master_fd >= 0) {
    size_t contig = RX_RING_CAP - eng->rx_tail;
    if (contig > eng->rx_count) contig = eng->rx_count;
    if (contig > 4096u) contig = 4096u;
    ssize_t wr = write(master_fd, eng->rx_ring + eng->rx_tail, contig);
    if (wr > 0) {
      eng->rx_tail = (eng->rx_tail + (size_t)wr) & (RX_RING_CAP - 1u);
      eng->rx_count -= (size_t)wr;
    } else break;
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
  eng->stats.preempt_recoveries++;
  gpio_set_clk(eng->gpio, false);
  (void)gpio_wait_until_ns(eng->gpio, gpio_now_ns(eng->gpio) + (uint64_t)SYNC2W_RESYNC_GUARD_LOW_US * 1000ULL);
  if (gpio_emit_ctrl_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, SYNC2W_NAK_POST_LOW_US) >= SYNC2W_PREEMPT_RESYNC_US) {
    eng->stats.preempt_recoveries++;
    gpio_set_clk(eng->gpio, false);
    (void)gpio_wait_until_ns(eng->gpio, gpio_now_ns(eng->gpio) + (uint64_t)SYNC2W_RESYNC_GUARD_LOW_US * 1000ULL);
  }
}

static void engine_emit_nak(Sync2wEngineC* eng, uint32_t post_low_us) {
  if (gpio_emit_ctrl_pulse_us(eng->gpio, SYNC2W_NAK_TARGET_US, post_low_us) >= SYNC2W_PREEMPT_RESYNC_US)
    engine_recover_long_preempt(eng);
}

static bool engine_emit_checked_ctrl(Sync2wEngineC* eng, uint32_t target_us, uint32_t post_low_us,
                                     uint32_t safe_min_us, uint32_t safe_max_us, bool nak_on_miss) {
  uint32_t dt = gpio_emit_ctrl_pulse_us(eng->gpio, target_us, post_low_us);
  if (dt >= SYNC2W_PREEMPT_RESYNC_US) { engine_recover_long_preempt(eng); return false; }
  if (dt < safe_min_us || dt > safe_max_us) {
    if (nak_on_miss) { eng->stats.preempt_recoveries++; engine_emit_nak(eng, SYNC2W_NAK_POST_LOW_US); }
    return false;
  }
  return true;
}

static void engine_emit_uplink_ack(Sync2wEngineC* eng, bool has_data) {
  if (!has_data) {
    (void)engine_emit_checked_ctrl(eng, SYNC2W_ACK_TARGET_US, SYNC2W_ACK_POST_LOW_US,
                                   SYNC2W_ACK_SAFE_MIN, SYNC2W_ACK_SAFE_MAX, true);
    return;
  }
  if (!engine_emit_checked_ctrl(eng, SYNC2W_ACK_TARGET_US, SYNC2W_ACK_DATA_GAP_US,
                                SYNC2W_ACK_SAFE_MIN, SYNC2W_ACK_SAFE_MAX, true)) return;
  uint64_t t_fall1 = eng->gpio->last_fall_ns, t_now = gpio_now_ns(eng->gpio);
  uint64_t gap_us = (t_now >= t_fall1) ? ((t_now - t_fall1) / 1000ULL) : 0ULL;
  if (gap_us < SYNC2W_ACK_GAP_SAFE_MIN || gap_us > SYNC2W_ACK_GAP_SAFE_MAX) {
    eng->stats.preempt_recoveries++;
    return;
  }
  (void)engine_emit_checked_ctrl(eng, SYNC2W_ACK_TARGET_US, SYNC2W_ACK_POST_LOW_US,
                                 SYNC2W_ACK_SAFE_MIN, SYNC2W_ACK_SAFE_MAX, true);
}

static void engine_sleep_ms(Sync2wEngineC* eng, uint32_t ms) {
  if (eng->gpio && eng->gpio->wait_hook_ns)
    (void)gpio_wait_until_ns(eng->gpio, gpio_now_ns(eng->gpio) + (uint64_t)ms * 1000000ULL);
  else sleep_ms(ms);
}

static void engine_send_exit(Sync2wEngineC* eng) {
  gpio_set_clk(eng->gpio, false);
  (void)gpio_wait_until_ns(eng->gpio, gpio_now_ns(eng->gpio) + (uint64_t)SYNC2W_RESYNC_GUARD_LOW_US * 1000ULL);
  uint32_t streak = 0u;
  uint64_t prev_pre_fall_ns = 0ULL, prev_post_fall_ns = 0ULL;
  bool have_prev_fall = false;
  for (uint32_t i = 0u; i < SYNC2W_EXIT_PULSE_COUNT + 6u; ++i) {
    uint64_t t_pre_rise = gpio_now_ns(eng->gpio);
    gpio_set_clk(eng->gpio, true);
    uint64_t t_post_rise = eng->gpio->last_edge_ns;
    if (streak > 0u && have_prev_fall) {
      uint64_t min_g = (t_pre_rise >= prev_post_fall_ns) ? ((t_pre_rise - prev_post_fall_ns) / 1000ULL) : 0ULL;
      uint64_t max_g = (t_post_rise >= prev_pre_fall_ns) ? ((t_post_rise - prev_pre_fall_ns) / 1000ULL) : 0ULL;
      if (min_g < 45ULL || max_g > 1900ULL) streak = 0u;
    }
    (void)gpio_wait_until_ns(eng->gpio, t_post_rise + (uint64_t)SYNC2W_EXIT_TARGET_US * 1000ULL);
    uint64_t t_pre_fall = gpio_now_ns(eng->gpio);
    gpio_set_clk(eng->gpio, false);
    uint64_t t_post_fall = eng->gpio->last_fall_ns;
    uint64_t min_high = (t_pre_fall >= t_post_rise) ? ((t_pre_fall - t_post_rise) / 1000ULL) : 0ULL;
    prev_pre_fall_ns = t_pre_fall;
    prev_post_fall_ns = t_post_fall;
    have_prev_fall = true;
    streak = (min_high >= 3100ULL) ? (streak + 1u) : 0u;
    (void)gpio_wait_until_ns(eng->gpio, t_post_fall + (uint64_t)SYNC2W_EXIT_GAP_US * 1000ULL);
    if (streak >= SYNC2W_EXIT_PULSE_COUNT) {
      break;
    }
  }
  gpio_set_clk(eng->gpio, true);
  eng->connected = false;
}

static bool engine_clock_byte_checked(Sync2wEngineC* eng, uint8_t* out_b) {
  uint32_t dt = 0u;
  *out_b = gpio_clock_read_byte(eng->gpio, &dt);
  if (dt >= SYNC2W_PREEMPT_RESYNC_US) { engine_recover_long_preempt(eng); return false; }
  if (dt >= SYNC2W_PREEMPT_CLK_WARN) {
    eng->stats.preempt_recoveries++;
    engine_emit_nak(eng, SYNC2W_NAK_POST_LOW_US);
    return false;
  }
  return true;
}

static bool engine_reject_bad_uplink(Sync2wEngineC* eng) {
  eng->stats.uplink_crc_retries++;
  engine_note_bad_uplink(eng);
  engine_emit_nak(eng, SYNC2W_NAK_POST_LOW_US);
  return false;
}

static bool engine_poll_uplink(Sync2wEngineC* eng, int master_fd, bool* out_more_tx, Sync2wUplinkMetaC* out_meta) {
  uint8_t frame[SYNC2W_FRAME_BYTES], b0 = 0u;
  if (out_more_tx) *out_more_tx = false;
  if (out_meta) memset(out_meta, 0, sizeof(*out_meta));
  if (!engine_clock_byte_checked(eng, &b0)) return false;
  if (b0 == SYNC2W_EMPTY_MAGIC) {
    eng->consecutive_bad_frames = 0u;
    eng->stats.uplink_empty_fast++;
    engine_emit_uplink_ack(eng, false);
    if (out_meta) out_meta->is_empty_fast = out_meta->crc_ok = 1u;
    return false;
  }
  if (b0 != SYNC2W_UPLINK_MAGIC) return engine_reject_bad_uplink(eng);

  frame[0] = b0;
  for (size_t i = 1u; i < 5u; ++i) if (!engine_clock_byte_checked(eng, &frame[i])) return false;
  const uint8_t ver = (uint8_t)((frame[1] >> 4u) & 0x0Fu), plen = frame[4];
  if (ver != SYNC2W_PROTO_VER || plen > SYNC2W_MAX_TX_PAYLOAD) return engine_reject_bad_uplink(eng);

  const size_t wire_len = SYNC2W_MIN_UPLINK_BYTES + (size_t)plen;
  for (size_t i = 5u; i < wire_len; ++i) if (!engine_clock_byte_checked(eng, &frame[i])) return false;

  Sync2wUplinkMetaC meta;
  if (!sync2w_decode_uplink_len(frame, wire_len, &meta)) {
    if (out_meta) *out_meta = meta;
    return engine_reject_bad_uplink(eng);
  }
  eng->consecutive_bad_frames = 0u;
  if (out_meta) *out_meta = meta;

  bool got_payload = false, has_data = (meta.payload_len > 0u);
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
  } else eng->stats.uplink_ack_frames++;

  engine_emit_uplink_ack(eng, has_data);
  if (out_more_tx) *out_more_tx = ((meta.flags & SYNC2W_FLAG_MORE_TX) != 0u);
  return got_payload;
}

static int engine_emit_dl_bits(Sync2wEngineC* eng, const uint8_t* wire, size_t flen) {
  for (size_t i = 0; i < flen; ++i) {
    for (int shift = 7; shift >= 0; --shift) {
      uint8_t bit = (uint8_t)((wire[i] >> shift) & 1u);
      uint32_t actual = gpio_emit_raw_pulse_us(
          eng->gpio, bit ? SYNC2W_DL_BIT1_TARGET_US : SYNC2W_DL_BIT0_TARGET_US, SYNC2W_DL_BIT_LOW_GAP_US);
      if (actual >= SYNC2W_PREEMPT_RESYNC_US) { engine_recover_long_preempt(eng); return -3; }
      if (bit) {
        if (actual < SYNC2W_DL_BIT1_SAFE_MIN || actual > SYNC2W_DL_BIT1_SAFE_MAX) {
          return (actual >= SYNC2W_DL_EXITED_SUSPECT_US) ? -2 : -1;
        }
      } else if (actual < SYNC2W_DL_BIT0_SAFE_MIN || actual > SYNC2W_DL_BIT0_SAFE_MAX) {
        return (actual >= SYNC2W_DL_EXITED_SUSPECT_US) ? -2 : -1;
      }
    }
  }
  return 0;
}

static bool engine_send_dl_chunk(Sync2wEngineC* eng, int master_fd,
                                 const uint8_t* payload, size_t len, int max_retries) {
  uint8_t wire[SYNC2W_MAX_DL_FRAME_BYTES], dl_seq = eng->next_dl_seq;
  size_t flen = sync2w_encode_downlink(dl_seq, payload, len, wire, sizeof(wire));
  eng->last_chunk_saw_peer = false;
  if (flen == 0u) return false;

  int err_attempt = 0;
  uint32_t rx_full_waits = 0u;
  while (err_attempt < max_retries) {
    uint32_t enter_dt = gpio_emit_ctrl_pulse_us(eng->gpio, SYNC2W_ENTER_DL_TARGET_US, SYNC2W_ENTER_DL_POST_LOW_US);
    if (enter_dt >= SYNC2W_PREEMPT_RESYNC_US) {
      engine_recover_long_preempt(eng);
      eng->stats.downlink_retries++;
      err_attempt++;
      continue;
    }
    if (enter_dt < SYNC2W_ENTER_DL_SAFE_MIN || enter_dt > SYNC2W_ENTER_DL_SAFE_MAX) {
      engine_emit_nak(eng, SYNC2W_NAK_POST_LOW_US);
      eng->stats.downlink_retries++;
      err_attempt++;
      continue;
    }

    bool bits_sent = false, left_dl = false, resynced_long = false;
    for (int r = 0; r < 12; ++r) {
      int rc = engine_emit_dl_bits(eng, wire, flen);
      if (rc == 0) { bits_sent = true; break; }
      if (rc == -3) { left_dl = resynced_long = true; break; }
      if (rc == -2) { left_dl = true; break; }
      eng->stats.downlink_restarts++;
      uint32_t rst_dt = gpio_emit_ctrl_pulse_us(eng->gpio, SYNC2W_ENTER_DL_TARGET_US, SYNC2W_ENTER_DL_POST_LOW_US);
      if (rst_dt >= SYNC2W_PREEMPT_RESYNC_US) { engine_recover_long_preempt(eng); left_dl = resynced_long = true; break; }
      if (rst_dt < SYNC2W_ENTER_DL_SAFE_MIN || rst_dt > SYNC2W_ENTER_DL_SAFE_MAX) { left_dl = true; break; }
    }

    if (bits_sent) {
      (void)engine_emit_checked_ctrl(eng, SYNC2W_COMMIT_TARGET_US, SYNC2W_COMMIT_POST_LOW_US,
                                     SYNC2W_COMMIT_SAFE_MIN, SYNC2W_COMMIT_SAFE_MAX, true);
    } else if (!left_dl) {
      engine_emit_nak(eng, SYNC2W_NAK_POST_LOW_US);
      eng->stats.downlink_retries++;
      err_attempt++;
      continue;
    } else if (!resynced_long) engine_emit_nak(eng, SYNC2W_NAK_POST_LOW_US);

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
          if ((meta.flags & SYNC2W_FLAG_RX_FULL) != 0u && (meta.flags & SYNC2W_FLAG_DL_ERR) == 0u &&
              rx_full_waits < SYNC2W_MAX_RX_FULL_WAITS) {
            rx_full_waits++;
            backed_off_rx_full = true;
            engine_sleep_ms(eng, 4u);
            Sync2wUplinkMetaC m2;
            bool more2 = false;
            (void)engine_poll_uplink(eng, master_fd, &more2, &m2);
            if (m2.crc_ok) eng->last_chunk_saw_peer = true;
          }
          break;
        }
      }
    }
    if (backed_off_rx_full) continue;
    err_attempt++;
    eng->stats.downlink_retries++;
    if (err_attempt >= 3) engine_sleep_ms(eng, 1u);
  }
  return false;
}

static size_t engine_send_dl_progress(Sync2wEngineC* eng, int master_fd,
                                      const uint8_t* data, size_t len, bool* out_saw_peer) {
  size_t off = 0u;
  while (off < len) {
    size_t chunk = (len - off > SYNC2W_DL_TX_CHUNK) ? SYNC2W_DL_TX_CHUNK : (len - off);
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
  if (reset_first) { engine_send_exit(eng); sleep_ms(30u); }
  for (int attempt = 0; attempt < 8 && !g_stop_requested; ++attempt) {
    eng->next_dl_seq = eng->last_tx_seq = 0u;
    eng->has_last_tx_seq = false;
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

typedef struct {
  int master_fd, slave_keepalive_fd;
  char slave_path[PATH_MAX], symlink_path[PATH_MAX];
} PtyBridgeC;

static void configure_raw_fd(int fd) {
  struct termios tio;
  if (tcgetattr(fd, &tio) == 0) {
    tio.c_iflag = tio.c_oflag = tio.c_lflag = 0;
    tio.c_cflag = CS8 | CREAD | CLOCAL;
    tio.c_cc[VMIN] = tio.c_cc[VTIME] = 0;
    tcsetattr(fd, TCSANOW, &tio);
  }
}

static int pty_open_bridge(PtyBridgeC* p, const char* symlink_path) {
  memset(p, 0, sizeof(*p));
  p->master_fd = p->slave_keepalive_fd = -1;
  int mfd = posix_openpt(O_RDWR | O_NOCTTY);
  if (mfd < 0) { perror("posix_openpt"); return -1; }
  char* sname = (grantpt(mfd) == 0 && unlockpt(mfd) == 0) ? ptsname(mfd) : NULL;
  if (!sname) { perror("grantpt/unlockpt/ptsname"); close(mfd); return -1; }
  int sfd = open(sname, O_RDWR | O_NOCTTY);
  if (sfd < 0) { perror("open(ptsname)"); close(mfd); return -1; }
  configure_raw_fd(sfd);
  configure_raw_fd(mfd);
  int fl = fcntl(mfd, F_GETFL, 0);
  if (fl >= 0) fcntl(mfd, F_SETFL, fl | O_NONBLOCK);
  (void)chmod(sname, 0660);
  char tmp_link[PATH_MAX];
  int tn = snprintf(tmp_link, sizeof(tmp_link), "%s.tmp.%ld", symlink_path, (long)getpid());
  if (tn <= 0 || (size_t)tn >= sizeof(tmp_link)) { close(sfd); close(mfd); return -1; }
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
    if (n > 0) { target[n] = '\0'; if (!strcmp(target, p->slave_path)) (void)unlink(p->symlink_path); }
  }
  if (p->slave_keepalive_fd >= 0) { close(p->slave_keepalive_fd); p->slave_keepalive_fd = -1; }
  if (p->master_fd >= 0) { close(p->master_fd); p->master_fd = -1; }
}

typedef struct {
  uint64_t sim_ns, rise_ns, last_fall_ns;
  bool clk_high, in_high, has_last_fall, miso_enabled;
  uint32_t pulse_count, stretch_pulse_idx, stretch_override_us, clocked_bits;
  uint32_t pulse_high_us[64], pulse_low_gap_us[64];
  volatile uint32_t* regs;
  uint32_t miso_mask, miso_bit_idx, rx_full_countdown;
  uint8_t miso_frame[SYNC2W_FRAME_BYTES], expected_dl_ack_seq;
} SelfTestSimClk;

static void selftest_update_miso_pin(SelfTestSimClk* s) {
  if (!s->regs || !s->miso_enabled) return;
  uint32_t byte_i = s->miso_bit_idx / 8u, bit_in_byte = 7u - (s->miso_bit_idx % 8u);
  uint8_t bit = (byte_i < SYNC2W_FRAME_BYTES) ? ((s->miso_frame[byte_i] >> bit_in_byte) & 1u) : 1u;
  if (bit) s->regs[REG_GPLEV0] |= s->miso_mask; else s->regs[REG_GPLEV0] &= ~s->miso_mask;
}

static uint64_t selftest_now_ns(void* ctx) { return ((SelfTestSimClk*)ctx)->sim_ns; }

static void selftest_wait_ns(void* ctx, uint64_t target_ns) {
  SelfTestSimClk* s = (SelfTestSimClk*)ctx;
  if (s->in_high && s->stretch_pulse_idx > 0u && (s->pulse_count + 1u) == s->stretch_pulse_idx) {
    s->sim_ns = s->rise_ns + (uint64_t)s->stretch_override_us * 1000ULL;
    s->stretch_pulse_idx = 0u;
    return;
  }
  if (target_ns > s->sim_ns) s->sim_ns = target_ns;
}

static void selftest_edge_hook(void* ctx, bool high, uint64_t ts_ns) {
  SelfTestSimClk* s = (SelfTestSimClk*)ctx;
  if (high == s->clk_high) return;
  s->clk_high = high;
  if (high) {
    s->in_high = true;
    s->rise_ns = ts_ns;
    if (s->has_last_fall && s->pulse_count < 64u)
      s->pulse_low_gap_us[s->pulse_count] = (uint32_t)((ts_ns - s->last_fall_ns) / 1000ULL);
  } else if (s->in_high) {
    s->in_high = false;
    uint32_t width_us = (uint32_t)((ts_ns - s->rise_ns) / 1000ULL);
    if (s->pulse_count < 64u) s->pulse_high_us[s->pulse_count++] = width_us;
    s->last_fall_ns = ts_ns;
    s->has_last_fall = true;
    if (!s->miso_enabled) return;
    if (width_us < 55u) {
      s->clocked_bits++;
      s->miso_bit_idx++;
      selftest_update_miso_pin(s);
    } else if (width_us >= 75u && width_us <= 240u) {
      if (s->rx_full_countdown > 0u) {
        s->rx_full_countdown--;
        memset(s->miso_frame, 0, sizeof(s->miso_frame));
        s->miso_frame[0] = 0xA5u;
        s->miso_frame[1] = (s->rx_full_countdown > 0u)
                               ? ((SYNC2W_PROTO_VER << 4u) | SYNC2W_FLAG_RX_FULL)
                               : (SYNC2W_PROTO_VER << 4u);
        s->miso_frame[3] = (s->rx_full_countdown > 0u) ? 0xFFu : s->expected_dl_ack_seq;
        uint16_t fcrc = sync2w_crc16_ccitt(s->miso_frame, 5u);
        s->miso_frame[5] = (uint8_t)(fcrc >> 8u);
        s->miso_frame[6] = (uint8_t)(fcrc & 0xFFu);
      }
      s->miso_bit_idx = 0u;
      selftest_update_miso_pin(s);
    } else if (width_us >= 800u) {
      s->miso_bit_idx = 0u;
      selftest_update_miso_pin(s);
    }
  }
}

#define ST_CHECK(cond, msg) \
  do { if (!(cond)) { fprintf(stderr, "SELF-TEST FAIL: %s\n", (msg)); return 1; } } while (0)

static int run_self_test(void) {
  ST_CHECK(sync2w_crc16_ccitt((const uint8_t*)"123456789", 9u) == 0x29B1u, "CRC16 vector 0x29B1");
  uint8_t dl[SYNC2W_MAX_DL_FRAME_BYTES];
  size_t flen = sync2w_encode_downlink(0x42u, (const uint8_t*)"#HELLO\n", 7u, dl, sizeof(dl));
  ST_CHECK(flen == 12u && dl[0] == 0x5Au && dl[1] == 0x42u && dl[2] == 7u, "downlink header mismatch");
  ST_CHECK(sync2w_crc16_ccitt(dl, 10u) == (uint16_t)(((uint16_t)dl[10] << 8u) | dl[11]), "downlink CRC");

  uint8_t up[SYNC2W_FRAME_BYTES] = {0};
  Sync2wUplinkMetaC meta;
  ST_CHECK(sync2w_decode_uplink(up, &meta) && meta.is_empty_fast, "empty fast uplink failed");
  up[0] = 0xA5u;
  up[1] = (SYNC2W_PROTO_VER << 4u) | SYNC2W_FLAG_MORE_TX;
  up[2] = 0x17u;
  up[3] = 0x42u;
  up[4] = 5u;
  memcpy(up + 5, "HELLO", 5u);
  uint16_t ucrc = sync2w_crc16_ccitt(up, 10u);
  up[10] = (uint8_t)(ucrc >> 8u);
  up[11] = (uint8_t)(ucrc & 0xFFu);
  ST_CHECK(sync2w_decode_uplink_len(up, 12u, &meta) && !meta.is_empty_fast && meta.version == 3u &&
           meta.tx_seq == 0x17u && meta.rx_ack_seq == 0x42u && meta.payload_len == 5u,
           "valid v3 compact uplink decode failed");
  ST_CHECK(sync2w_decode_uplink(up, &meta) && meta.crc_ok, "valid v3 64B buffer decode failed");

  for (uint8_t bad_v = 1u; bad_v <= 2u; ++bad_v) {
    uint8_t up_old[SYNC2W_FRAME_BYTES];
    memcpy(up_old, up, sizeof(up_old));
    up_old[1] = (uint8_t)((bad_v << 4u) | SYNC2W_FLAG_MORE_TX);
    uint16_t ocrc = sync2w_crc16_ccitt(up_old, 10u);
    up_old[10] = (uint8_t)(ocrc >> 8u);
    up_old[11] = (uint8_t)(ocrc & 0xFFu);
    ST_CHECK(sync2w_decode_uplink(up_old, &meta) == 0, "legacy ver=1/2 uplink frame was not rejected");
  }
  up[7] ^= 0x01u;
  ST_CHECK(sync2w_decode_uplink(up, &meta) == 0, "corrupted v3 uplink unexpectedly passed");

  char err[256];
  ST_CHECK(sync2w_validate_pins(23, 22, 0, err, sizeof(err)) != 0, "BCM23 clk_pin was not blocked");
  ST_CHECK(sync2w_validate_pins(7, 23, 0, err, sizeof(err)) != 0, "BCM23 miso_pin was not blocked");
  ST_CHECK(sync2w_validate_pins(14, 22, 0, err, sizeof(err)) != 0, "BCM14 GNSS pin was not blocked");
  ST_CHECK(sync2w_validate_pins(7, 22, 0, err, sizeof(err)) == 0, "valid pins 7/22 rejected");

  uint32_t fake_regs[GPIOMEM_MAP_BYTES / 4u] = {0};
  fake_regs[REG_GPFSEL0 + 2u] = (1u << 9u) | (1u << 6u);
  int corrected = 0;
  ST_CHECK(sync2w_gpiomem_setup_buffer(fake_regs, 7, 22, &corrected) == 0 && corrected &&
           get_pin_fsel(fake_regs, 23) == 0u && get_pin_fsel(fake_regs, 22) == 0u &&
           get_pin_fsel(fake_regs, 7) == 1u && fake_regs[REG_GPSET0] == (1u << 7u),
           "gpiomem C-01 register state mismatch");

  GpioMemCtx slow_ctx = {0};
  slow_ctx.regs = fake_regs;
  slow_ctx.clk_pin = 7;
  slow_ctx.miso_pin = 22;
  slow_ctx.clk_mask = 1u << 7u;
  slow_ctx.miso_mask = 1u << 22u;
  slow_ctx.half_period_ns = 4000u;
  uint32_t max_high_us = 0u;
  (void)gpio_clock_read_byte(&slow_ctx, &max_high_us);
  ST_CHECK(max_high_us < SYNC2W_PREEMPT_CLK_WARN, "per-bit max_high_us falsely tripped preemption warn");

  SelfTestSimClk sim = {0};
  sim.sim_ns = 1000000000ULL;
  GpioMemCtx vctx = slow_ctx;
  vctx.half_period_ns = 500u;
  vctx.now_hook_ns = selftest_now_ns;
  vctx.wait_hook_ns = selftest_wait_ns;
  vctx.edge_hook = selftest_edge_hook;
  vctx.hook_ctx = &sim;

  Sync2wEngineC veng;
  memset(&veng, 0, sizeof(veng));
  veng.gpio = &vctx;
  veng.connected = true;

  gpio_set_clk(&vctx, false);
  (void)gpio_clock_read_byte(&vctx, &max_high_us);
  sim.pulse_count = 0u;
  engine_emit_uplink_ack(&veng, false);
  ST_CHECK(sim.pulse_count == 1u && sim.pulse_high_us[0] >= 75u && sim.pulse_high_us[0] <= 240u,
           "single-pulse ACK width mismatch");
  ST_CHECK(sim.pulse_low_gap_us[0] >= SYNC2W_PRE_CTRL_LOW_US,
           "pre-control 12us low guard violated after 500ns clock byte");

  sim.pulse_count = 0u;
  engine_emit_uplink_ack(&veng, true);
  ST_CHECK(sim.pulse_count == 2u &&
           sim.pulse_high_us[0] >= 75u && sim.pulse_high_us[0] <= 240u &&
           sim.pulse_high_us[1] >= 75u && sim.pulse_high_us[1] <= 240u &&
           sim.pulse_low_gap_us[1] >= 12u && sim.pulse_low_gap_us[1] <= 250u,
           "dual-pulse ACK_DATA waveform mismatch");

  sim.pulse_count = 0u;
  sim.stretch_pulse_idx = 1u;
  sim.stretch_override_us = 85u;
  const uint8_t one_byte = 0x80u;
  ST_CHECK(engine_emit_dl_bits(&veng, &one_byte, 1u) == 0 && veng.connected,
           "relaxed 85us bit-1 pulse was rejected");

  sim.pulse_count = 0u;
  sim.stretch_pulse_idx = 1u;
  sim.stretch_override_us = 3500u;
  int dl_rc = engine_emit_dl_bits(&veng, &one_byte, 1u);
  ST_CHECK(dl_rc == -3 && veng.connected && veng.stats.preempt_recoveries > 0u &&
           sim.pulse_count == 2u && sim.pulse_low_gap_us[1] > 2000u &&
           sim.pulse_high_us[1] >= 800u && sim.pulse_high_us[1] <= 1500u,
           ">=3000us preemption dropped connection or missed >2000us guard+NAK");

  sim.pulse_count = 0u;
  sim.has_last_fall = false;
  engine_send_exit(&veng);
  ST_CHECK(!veng.connected && sim.clk_high && sim.pulse_count == 3u &&
           sim.pulse_high_us[0] >= 3000u && sim.pulse_high_us[1] >= 3000u && sim.pulse_high_us[2] >= 3000u &&
           sim.pulse_low_gap_us[1] >= 40u && sim.pulse_low_gap_us[1] <= 2000u &&
           sim.pulse_low_gap_us[2] >= 40u && sim.pulse_low_gap_us[2] <= 2000u,
           "3-pulse EXIT_TO_UART waveform mismatch");

  sim.regs = fake_regs;
  sim.miso_mask = slow_ctx.miso_mask;
  sim.miso_enabled = true;
  gpio_set_clk(&vctx, false);
  memset(&veng, 0, sizeof(veng));
  veng.gpio = &vctx;
  veng.connected = true;

  memset(sim.miso_frame, 0, sizeof(sim.miso_frame));
  sim.miso_frame[0] = 0xA5u;
  sim.miso_frame[1] = (SYNC2W_PROTO_VER << 4u);
  sim.miso_frame[2] = 0x05u;
  sim.miso_frame[4] = 4u;
  memcpy(sim.miso_frame + 5, "PONG", 4u);
  uint16_t pcrc = sync2w_crc16_ccitt(sim.miso_frame, 9u);
  sim.miso_frame[9] = (uint8_t)(pcrc >> 8u);
  sim.miso_frame[10] = (uint8_t)(pcrc & 0xFFu);
  sim.miso_bit_idx = sim.clocked_bits = 0u;
  selftest_update_miso_pin(&sim);

  bool more_out = true;
  Sync2wUplinkMetaC poll_meta;
  ST_CHECK(engine_poll_uplink(&veng, -1, &more_out, &poll_meta) &&
           sim.clocked_bits == 88u && veng.rx_count == 4u &&
           memcmp(veng.rx_ring, "PONG", 4u) == 0 && !more_out && veng.connected,
           "closed-loop v3 variable-length engine_poll_uplink failed");

  sim.miso_frame[1] = (2u << 4u);
  sim.miso_bit_idx = sim.clocked_bits = 0u;
  selftest_update_miso_pin(&sim);
  ST_CHECK(!engine_poll_uplink(&veng, -1, &more_out, &poll_meta) && sim.clocked_bits == 40u,
           "ver!=3 header did not early-stop at byte 5");

  memset(sim.miso_frame, 0xFF, sizeof(sim.miso_frame));
  for (uint32_t k = 0u; k < SYNC2W_MAX_BAD_FRAMES; ++k) {
    sim.miso_bit_idx = 0u;
    selftest_update_miso_pin(&sim);
    (void)engine_poll_uplink(&veng, -1, &more_out, &poll_meta);
  }
  ST_CHECK(!veng.connected, "24 consecutive 0xFF frames did not trigger disconnect");

  veng.connected = true;
  veng.next_dl_seq = sim.expected_dl_ack_seq = 0x11u;
  sim.rx_full_countdown = 40u;
  ST_CHECK(engine_send_dl_chunk(&veng, -1, (const uint8_t*)"PING\n", 5u, 8) &&
           veng.connected && veng.last_chunk_saw_peer && veng.next_dl_seq == 0x12u,
           "online RX_FULL backpressure broke engine_send_dl_chunk");

  printf("sync2w_fast: SELF-TEST PASS\n");
  return 0;
}

static bool parse_long_strict(const char* arg, long min_v, long max_v, long* out_v) {
  if (!arg || !*arg || !out_v) return false;
  char* endp = NULL;
  errno = 0;
  long v = strtol(arg, &endp, 10);
  if (errno != 0 || endp == arg || *endp != '\0' || v < min_v || v > max_v) return false;
  *out_v = v;
  return true;
}

static void log_stats_line(const Sync2wEngineC* eng, uint64_t last_rx_bytes, double dt) {
  double rate = (double)(eng->stats.rx_bytes - last_rx_bytes) / (dt > 0.0001 ? dt : 0.0001);
  double uni_kbps = (eng->stats.uni_rx_ns > 0ULL)
                        ? (((double)eng->stats.uni_rx_bytes / ((double)eng->stats.uni_rx_ns / 1e9)) / 1024.0)
                        : 0.0;
  fprintf(stderr,
          "sync2w_fast: stats rx=%lluB (%.1f B/s) tx=%lluB frames=%llu empty=%llu "
          "crc_retry=%llu dl_ok=%llu dl_rst=%llu preempt=%llu handshakes=%llu pty_drop=%llu uni_kbps=%.2f\n",
          (unsigned long long)eng->stats.rx_bytes, rate, (unsigned long long)eng->stats.tx_bytes,
          (unsigned long long)eng->stats.uplink_data_frames, (unsigned long long)eng->stats.uplink_empty_fast,
          (unsigned long long)eng->stats.uplink_crc_retries, (unsigned long long)eng->stats.downlink_frames_ok,
          (unsigned long long)eng->stats.downlink_restarts, (unsigned long long)eng->stats.preempt_recoveries,
          (unsigned long long)eng->stats.handshakes, (unsigned long long)eng->pty_rx_dropped, uni_kbps);
}

int main(int argc, char** argv) {
  const char *pty_path = "/run/ttySCOUT0", *gpiomem_path = "/dev/gpiomem";
  int clk_pin = DEFAULT_CLK_PIN, miso_pin = DEFAULT_MISO_PIN, cpu_pin = -2, rt_prio = 0;
  uint32_t half_period_ns = 500u, idle_sleep_us = 2000u, stats_interval_s = 10u;
  int unload_rfu = 0, enforce_ext_usb_zero = 0, allow_gnss_pins = 0, check_only = 0;

  for (int i = 1; i < argc; ++i) {
    long v = 0;
    if (!strcmp(argv[i], "--self-test")) return run_self_test();
    else if (!strcmp(argv[i], "--pty") && i + 1 < argc) pty_path = argv[++i];
    else if (!strcmp(argv[i], "--gpiomem") && i + 1 < argc) gpiomem_path = argv[++i];
    else if (!strcmp(argv[i], "--clk-pin") && i + 1 < argc && parse_long_strict(argv[++i], 0, 27, &v)) clk_pin = (int)v;
    else if (!strcmp(argv[i], "--miso-pin") && i + 1 < argc && parse_long_strict(argv[++i], 0, 27, &v)) miso_pin = (int)v;
    else if (!strcmp(argv[i], "--half-period-ns") && i + 1 < argc && parse_long_strict(argv[++i], 150, 20000, &v)) half_period_ns = (uint32_t)v;
    else if (!strcmp(argv[i], "--idle-sleep-ms") && i + 1 < argc && parse_long_strict(argv[++i], 0, 100, &v)) idle_sleep_us = (uint32_t)(v * 1000L);
    else if (!strcmp(argv[i], "--idle-sleep-us") && i + 1 < argc && parse_long_strict(argv[++i], 0, 100000, &v)) idle_sleep_us = (uint32_t)v;
    else if (!strcmp(argv[i], "--stats-interval") && i + 1 < argc && parse_long_strict(argv[++i], 0, 3600, &v)) stats_interval_s = (uint32_t)v;
    else if (!strcmp(argv[i], "--cpu") && i + 1 < argc && parse_long_strict(argv[++i], -1, 255, &v)) cpu_pin = (int)v;
    else if (!strcmp(argv[i], "--rt-prio") && i + 1 < argc && parse_long_strict(argv[++i], 0, 99, &v)) rt_prio = (int)v;
    else if (!strcmp(argv[i], "--rt")) rt_prio = 50;
    else if (!strcmp(argv[i], "--unload-rfu")) unload_rfu = 1;
    else if (!strcmp(argv[i], "--enforce-ext-usb-zero")) enforce_ext_usb_zero = 1;
    else if (!strcmp(argv[i], "--allow-gnss-pins")) allow_gnss_pins = 1;
    else if (!strcmp(argv[i], "--check-only")) check_only = 1;
    else { fprintf(stderr, "sync2w_fast: invalid CLI option\n"); return 2; }
  }

  char err[512];
  if (sync2w_check_guards(clk_pin, miso_pin, unload_rfu, enforce_ext_usb_zero, allow_gnss_pins, NULL, err, sizeof(err)) != 0) {
    fprintf(stderr, "sync2w_fast: %s\n", err);
    return 1;
  }
  if (check_only) {
    printf("sync2w_fast: pre-flight guards PASS (clk=BCM%d miso=BCM%d BCM23=INPUT-protected)\n", clk_pin, miso_pin);
    return 0;
  }

  apply_linux_tuning(cpu_pin, rt_prio);
  signal(SIGINT, on_signal);
  signal(SIGTERM, on_signal);
  signal(SIGPIPE, SIG_IGN);

  GpioMemCtx gpio;
  if (gpiomem_open(&gpio, gpiomem_path, clk_pin, miso_pin, half_period_ns) != 0) return 1;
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
  if (pty_open_bridge(&pty, pty_path) != 0) { engine_send_exit(&eng); gpiomem_close(&gpio); return 3; }

  fprintf(stderr, "sync2w_fast: ready %s -> %s (backend=c-mmap v3 half_period=%uns clk=BCM%d miso=BCM%d)\n",
          pty.symlink_path, pty.slave_path, half_period_ns, clk_pin, miso_pin);

  uint64_t last_stats_ns = now_ns(), last_rx_bytes = 0u;
  uint32_t idle_streak = 0u;
  while (!g_stop_requested) {
    bool active = false;
    engine_flush_pty(&eng, pty.master_fd);
    if (!eng.connected) {
      if (!engine_handshake(&eng, true)) { sleep_ms(50u); continue; }
      idle_streak = 0u;
    }

    struct pollfd pfd = {pty.master_fd, POLLIN, 0};
    if (eng.tx_pending_len < TX_PENDING_CAP && poll(&pfd, 1, 0) > 0 && (pfd.revents & POLLIN)) {
      size_t room = (TX_PENDING_CAP - eng.tx_pending_len > 256u) ? 256u : (TX_PENDING_CAP - eng.tx_pending_len);
      ssize_t rn = read(pty.master_fd, eng.tx_pending + eng.tx_pending_len, room);
      if (rn > 0) eng.tx_pending_len += (size_t)rn;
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
        eng.connected = false;
        if (engine_handshake(&eng, true) && eng.tx_pending_len > 0u) {
          size_t rem = (eng.tx_pending_len > 256u) ? 256u : eng.tx_pending_len;
          bool saw_peer2 = false;
          size_t sent2 = engine_send_dl_progress(&eng, pty.master_fd, eng.tx_pending, rem, &saw_peer2);
          if (sent2 > 0u) {
            memmove(eng.tx_pending, eng.tx_pending + sent2, eng.tx_pending_len - sent2);
            eng.tx_pending_len -= sent2;
          }
          if (sent2 < rem && !saw_peer2) { eng.connected = false; continue; }
        } else continue;
      }
    }

    uint64_t burst_t0_ns = 0ULL, burst_t1_ns = 0ULL;
    uint32_t burst_frames = 0u;
    size_t burst_payload_bytes = 0u;
    for (int burst = 0; burst < SYNC2W_BURST_MAX_FRAMES && eng.connected && !g_stop_requested; ++burst) {
      bool more = false;
      Sync2wUplinkMetaC meta;
      uint64_t t_pre = now_ns();
      if (engine_poll_uplink(&eng, pty.master_fd, &more, &meta)) {
        active = true;
        idle_streak = 0u;
        if (burst_frames == 0u) burst_t0_ns = t_pre;
        burst_frames++;
        burst_payload_bytes += meta.payload_len;
        burst_t1_ns = now_ns();
      }
      if (!more) break;
    }
    if (burst_frames >= 6u && burst_payload_bytes >= 300u && burst_t1_ns > burst_t0_ns) {
      eng.stats.uni_rx_bytes += (uint64_t)burst_payload_bytes;
      eng.stats.uni_rx_ns += (burst_t1_ns - burst_t0_ns);
    }

    if (!active && idle_sleep_us > 0u) {
      idle_streak++;
      int wait_ms = (int)(idle_sleep_us / 1000u);
      if (idle_streak >= 6u && wait_ms < 20) wait_ms = 20;
      else if (idle_streak >= 2u && wait_ms < 6) wait_ms = 6;
      if (wait_ms > 0) {
        pfd.fd = pty.master_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        (void)poll(&pfd, 1, wait_ms);
      } else sleep_us(idle_sleep_us);
    }

    if (stats_interval_s > 0u) {
      uint64_t now = now_ns();
      if (now - last_stats_ns >= (uint64_t)stats_interval_s * 1000000000ULL) {
        log_stats_line(&eng, last_rx_bytes, (double)(now - last_stats_ns) / 1e9);
        last_rx_bytes = eng.stats.rx_bytes;
        last_stats_ns = now;
      }
    }
  }

  uint64_t end_ns = now_ns();
  log_stats_line(&eng, last_rx_bytes, (end_ns > last_stats_ns) ? ((double)(end_ns - last_stats_ns) / 1e9) : 0.001);
  fprintf(stderr, "sync2w_fast: exiting SYNC-2W cleanly...\n");
  engine_send_exit(&eng);
  pty_close_bridge(&pty);
  gpiomem_close(&gpio);
  return 0;
}

#endif /* !SYNC2W_SHARED_LIB */
