// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include "companion_engine.h"
#include "mock_hal.h"
#include "sync2w_codec.h"

namespace {

using namespace c5c;

struct XorShift32 {
  uint32_t s = 0x13579BDFUL;
  uint32_t next() {
    uint32_t x = s;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    s = x;
    return x;
  }
};

static void feedStr(CompanionEngine& engine, PortId port, const char* s) {
  engine.feedBytes(port, reinterpret_cast<const uint8_t*>(s), strlen(s));
}

static bool verifyNmeaLineChecksum(const std::string& line) {
  if (line.size() < 6U || line[0] != '@' || line.back() != '\n') return false;
  const size_t star = line.rfind('*');
  if (star == std::string::npos || star + 4U != line.size()) return false;
  const uint8_t expected = Sync2WireCodec::computeNmeaXor(line.data() + 1U, star - 1U);
  char hex[3];
  snprintf(hex, sizeof(hex), "%02X", static_cast<unsigned>(expected));
  return line[star + 1U] == hex[0] && line[star + 2U] == hex[1];
}

// Host-side SYNC-2W v2 pulse & wire simulator driving MockHal::sync2wClockEdge()
// and shifting real bits out of MockHal's simulated 64B GPSPI2 FIFO.
struct Sync2wHostSim {
  MockHal& hal;
  CompanionEngine& engine;
  uint64_t t_us = 1000000ULL;
  uint8_t next_dl_seq = 0U;

  Sync2wHostSim(MockHal& h, CompanionEngine& e) : hal(h), engine(e) {
    t_us = static_cast<uint64_t>(hal.now_ms_) * 1000ULL + 1000ULL;
  }

  void syncNowMs() {
    hal.now_ms_ = static_cast<uint32_t>(t_us / 1000ULL);
    std::lock_guard<std::mutex> lock(hal.sync2w_mux_);
    hal.sync2w_now_us_ = t_us;
  }

  Sync2wEdgeAction emitPulse(uint32_t high_us, uint32_t low_gap_us = 20U) {
    (void)hal.sync2wClockEdge(true, t_us);
    t_us += high_us;
    const Sync2wEdgeAction act = hal.sync2wClockEdge(false, t_us);
    t_us += low_gap_us;
    syncNowMs();
    return act;
  }

  void emitDualAckData(uint32_t high_us = 210U, uint32_t inter_gap_us = 40U, uint32_t tail_low_us = 20U) {
    (void)emitPulse(high_us, inter_gap_us);
    (void)emitPulse(high_us, tail_low_us);
  }

  void emitTripleExit(uint32_t high_us = 4500U, uint32_t gap1_us = 120U, uint32_t gap2_us = 120U) {
    (void)emitPulse(high_us, gap1_us);
    (void)emitPulse(high_us, gap2_us);
    (void)emitPulse(high_us, 20U);
  }

  uint8_t clockReadByte(uint32_t half_us = 4U) {
    uint8_t val = 0U;
    for (int b = 7; b >= 0; --b) {
      uint8_t bit = 0U;
      (void)hal.sync2wClockEdge(true, t_us, &bit);
      t_us += half_us;
      (void)hal.sync2wClockEdge(false, t_us);
      t_us += half_us;
      val = static_cast<uint8_t>((val << 1U) | (bit & 1U));
    }
    syncNowMs();
    return val;
  }

  void clockReadBytes(uint8_t* out, size_t nbytes, uint32_t half_us = 4U) {
    for (size_t i = 0U; i < nbytes; ++i) {
      out[i] = clockReadByte(half_us);
    }
    t_us += 12U;
    syncNowMs();
  }

  void drainRxToEngine() {
    int b = -1;
    while ((b = hal.sync2wReadRxByte()) >= 0) {
      engine.feedByte(kPortUart1, static_cast<uint8_t>(b));
    }
  }

  // Sends one downlink frame over GPIO6 PWM with optional mid-frame preemption restart
  uint8_t sendDownlinkBytes(const uint8_t* data,
                            size_t len,
                            bool inject_preempt_restart = false,
                            bool use_explicit_seq = false,
                            uint8_t explicit_seq = 0U) {
    assert(len <= kC5cSync2wMaxDlPayload);
    uint8_t frame[kC5cSync2wMaxDlFrameBytes];
    const uint8_t seq = use_explicit_seq ? explicit_seq : next_dl_seq++;
    const size_t flen = Sync2WireCodec::encodeDownlinkFrame(seq, data, len, frame, sizeof(frame));
    assert(flen == 5U + len);

    // Enter downlink sub-state (560 us pulse)
    (void)emitPulse(560U, 20U);
    assert(hal.sync2w_codec_.state() == Sync2wState::DownlinkPwm);

    if (inject_preempt_restart) {
      // Send a partial prefix + one OS-preempted distorted pulse (135 us dead-band), then RESTART_DOWNLINK
      const size_t partial_bytes = (flen > 2U) ? 2U : 1U;
      for (size_t i = 0U; i < partial_bytes; ++i) {
        for (int b = 7; b >= 0; --b) {
          (void)emitPulse(((frame[i] >> b) & 1U) ? 38U : 8U, 10U);
        }
      }
      (void)emitPulse(135U, 15U);  // Distorted pulse inside v2 dead band (116..159 us)
      (void)emitPulse(560U, 20U);  // RESTART_DOWNLINK clears partial & malformed flag
      assert(hal.sync2w_codec_.state() == Sync2wState::DownlinkPwm);
    }

    for (size_t i = 0U; i < flen; ++i) {
      for (int b = 7; b >= 0; --b) {
        (void)emitPulse(((frame[i] >> b) & 1U) ? 38U : 8U, 10U);
      }
    }
    // COMMIT (220 us) -> returns to UplinkSpi and synchronously reloads GPSPI2 in ISR
    (void)emitPulse(220U, 20U);
    assert(hal.sync2w_codec_.state() == Sync2wState::UplinkSpi);
    return seq;
  }

  void sendDownlinkStr(const char* s, bool inject_preempt_restart = false) {
    const size_t total = strlen(s);
    size_t off = 0U;
    while (off < total) {
      const size_t chunk = ((total - off) > kC5cSync2wMaxDlPayload) ? kC5cSync2wMaxDlPayload : (total - off);
      (void)sendDownlinkBytes(reinterpret_cast<const uint8_t*>(s + off),
                              chunk,
                              inject_preempt_restart);
      drainRxToEngine();
      off += chunk;
    }
  }

  // Pulls all currently queued uplink bytes strictly via synchronous ISR reloads:
  // - 0x00 fast-empty frame (8 clocks) + single ACK pulse primes any newly queued TX bytes
  // - 0xA5 ACK-only frame (512 clocks) + single ACK pulse
  // - 0xA5 data frame (512 clocks) + dual-pulse ACK_DATA (2x 210us, 40us gap)
  std::string drainUplinkString(size_t max_frames = 128U) {
    std::string out;
    bool saw_empty_once = false;
    for (size_t i = 0U; i < max_frames; ++i) {
      t_us += 20U;
      syncNowMs();
      engine.tick();

      uint8_t wire[kC5cSync2wFrameBytes]{};
      wire[0] = clockReadByte();
      if (wire[0] == kC5cSync2wEmptyMagic) {
        t_us += 12U;
        // Single-pulse ACK on empty frame synchronously loads newly queued TX ring bytes in ISR
        (void)emitPulse(210U, 20U);
        if (saw_empty_once && hal.sync2w_codec_.activeFrameIsEmpty() &&
            hal.sync2w_codec_.txAvailable() == 0U) {
          break;
        }
        saw_empty_once = true;
        continue;
      }
      saw_empty_once = false;
      clockReadBytes(wire + 1U, kC5cSync2wFrameBytes - 1U);
      Sync2wUplinkMeta meta{};
      const bool ok = Sync2WireCodec::decodeUplinkFrame(wire, &meta);
      assert(ok);
      assert(meta.version == kC5cSync2wProtoVer && kC5cSync2wProtoVer == 2U);
      if (meta.payload_len > 0U) {
        out.append(reinterpret_cast<const char*>(wire + 5U), meta.payload_len);
        emitDualAckData(210U, 40U, 20U);
      } else {
        (void)emitPulse(210U, 20U);
      }
      if ((meta.flags & kSync2wFlagMoreTx) == 0U && hal.sync2w_codec_.activeFrameIsEmpty() &&
          hal.sync2w_codec_.txAvailable() == 0U) {
        break;
      }
    }
    return out;
  }
};

// ---------------------------------------------------------------------------
// 1. 4-layer #SYNC2W,1*7F gate & QUIET_HIZ protection tests
// ---------------------------------------------------------------------------
static void test_control_command_4_layer_gate() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();

  assert(!hal.isUartTxAttached());
  assert(!hal.isSync2wActive());

  // Layer 2: kPortUsb must reject #SYNC2W,1*7F with @A,0,SYNC2W,err,port*<HH>
  hal.clearOutputs();
  feedStr(engine, kPortUsb, "#SYNC2W,1*7F\n");
  assert(!hal.isSync2wActive());
  assert(!hal.isUartTxAttached());
  assert(hal.usb_lines_.size() == 1U);
  assert(hal.usb_lines_[0].find("@A,0,SYNC2W,err,port*") == 0U);
  assert(verifyNmeaLineChecksum(hal.usb_lines_[0]));

  // USB also rejects #SYNC2W,0*7E with err,port
  hal.clearOutputs();
  feedStr(engine, kPortUsb, "#SYNC2W,0*7E\n");
  assert(hal.usb_lines_.size() == 1U);
  assert(hal.usb_lines_[0].find("@A,0,SYNC2W,err,port*") == 0U);
  assert(verifyNmeaLineChecksum(hal.usb_lines_[0]));

  // Layer 2b: reserved ports (PortId 2, 3) MUST be silently ignored and never upgrade UART1
  hal.clearOutputs();
  feedStr(engine, static_cast<PortId>(2U), "#SYNC2W,1*7F\n");
  feedStr(engine, static_cast<PortId>(3U), "#SYNC2W,1*7F\n");
  assert(!hal.isSync2wActive());
  assert(!hal.isUartTxAttached());
  assert(hal.uart_attach_calls_ == 0);
  assert(hal.port_lines_[2U].empty());
  assert(hal.port_lines_[3U].empty());

  // Layer 1, 3, 4 on detached UART1 (QUIET_HIZ): malformed / bad csum / bad arg / framing err
  // MUST emit 0 bytes and NEVER wake GPIO7 TX
  hal.clearOutputs();
  feedStr(engine, kPortUart1, "#SYNC2W,1\n");           // Missing mandatory *HH
  feedStr(engine, kPortUart1, "#SYNC2W,1*00\n");        // Wrong XOR checksum
  feedStr(engine, kPortUart1, "#SYNC2W,1**7F\n");       // Multiple '*'
  feedStr(engine, kPortUart1, "#SYNC2W,1*ZZ\n");        // Invalid hex digits
  feedStr(engine, kPortUart1, "#SYNC2W*\n");            // Truncated star
  feedStr(engine, kPortUart1, "#SYNC2W,2*7C\n");        // Valid XOR for '2', invalid mode arg
  feedStr(engine, kPortUart1, "#SYNC2W,1*7FX\n");       // Trailing garbage
  feedStr(engine, kPortUart1, "#SYNC2W,0*7E\n");        // Downgrade while already QUIET_HIZ -> silent
  // Oversized >240B line containing #SYNC2W prefix -> discarded by LineAccumulator
  std::string long_line = "#SYNC2W,1,";
  long_line.append(250U, 'A');
  long_line.push_back('\n');
  feedStr(engine, kPortUart1, long_line.c_str());
  // Hardware framing error mid-command
  feedStr(engine, kPortUart1, "#SYNC2W,");
  engine.notifyPortHardwareError(kPortUart1);
  feedStr(engine, kPortUart1, "1*7F\n");
  // Non-printable noise byte mid-command
  const uint8_t noisy[] = {'#', 'S', 'Y', 'N', 'C', 0x01U, '2', 'W', ',', '1', '*', '7', 'F', '\n'};
  engine.feedBytes(kPortUart1, noisy, sizeof(noisy));

  assert(!hal.isUartTxAttached());
  assert(hal.uart_attach_calls_ == 0);
  assert(!hal.isSync2wActive());
  assert(hal.uart_lines_.empty());

  // When UART1 TX is already attached, invalid csum/arg returns explicit error ACKs
  hal.uartTxAttach();
  hal.clearOutputs();
  feedStr(engine, kPortUart1, "#SYNC2W,1*00\n");
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0].find("@A,0,SYNC2W,err,csum*") == 0U);
  assert(verifyNmeaLineChecksum(hal.uart_lines_[0]));

  hal.clearOutputs();
  feedStr(engine, kPortUart1, "#SYNC2W,2*7C\n");
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0].find("@A,0,SYNC2W,err,arg*") == 0U);
  assert(verifyNmeaLineChecksum(hal.uart_lines_[0]));
  hal.uartTxDetach();

  // Pre-check hardware capability failure (canEnterSync2w() == false): emits ONLY err,hw (NO false ok,1!)
  hal.sync2w_supported_ = false;
  hal.clearOutputs();
  feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
  assert(!hal.isSync2wActive());
  assert(!hal.isUartTxAttached());
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0].find("@A,0,SYNC2W,err,hw*") == 0U);
  assert(verifyNmeaLineChecksum(hal.uart_lines_[0]));

  // Runtime enterSync2w() failure (after canEnterSync2w() == true) re-attaches TX to emit err,hw then QUIET_HIZ
  hal.sync2w_supported_ = true;
  hal.sync2w_enter_runtime_fail_ = true;
  hal.clearOutputs();
  feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
  assert(!hal.isSync2wActive());
  assert(!hal.isUartTxAttached());
  assert(hal.uart_lines_.size() == 2U);
  assert(hal.uart_lines_[0].find("@A,0,SYNC2W,ok,1*") == 0U);
  assert(hal.uart_lines_[1].find("@A,0,SYNC2W,err,hw*") == 0U);
  assert(verifyNmeaLineChecksum(hal.uart_lines_[1]));
  hal.sync2w_enter_runtime_fail_ = false;

  // Exact valid #SYNC2W,1*7F on kPortUart1 upgrades cleanly
  hal.sync2w_supported_ = true;
  hal.clearOutputs();
  feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());
  assert(hal.sync2w_enter_calls_ == 1);
  assert(!hal.uart_tx_attached_);     // Physical UART1 TX detached
  assert(hal.isUartTxAttached());     // Logical kPortUart1 TX path active for all 5 protocols
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0].find("@A,0,SYNC2W,ok,1*") == 0U);
  assert(verifyNmeaLineChecksum(hal.uart_lines_[0]));

  // Idempotent #SYNC2W,1*7F while already in SYNC-2W returns ok,1 over SYNC-2W TX without re-entering
  Sync2wHostSim sim(hal, engine);
  sim.sendDownlinkStr("#SYNC2W,1*7F\n");
  const std::string idem_reply = sim.drainUplinkString();
  assert(hal.sync2w_enter_calls_ == 1);
  assert(idem_reply.find("@A,0,SYNC2W,ok,1*") == 0U);
  assert(verifyNmeaLineChecksum(idem_reply));

  // Protocol version mismatch guard: kC5cSync2wProtoVer MUST be 2; v1/v3 frames with valid CRC fail fast
  static_assert(kC5cSync2wProtoVer == 2U, "SYNC-2W v2 must stamp ver_flags high nibble = 2");
  for (uint8_t bad_ver : {0U, 1U, 3U, 15U}) {
    uint8_t bad_ver_frame[kC5cSync2wFrameBytes]{};
    bad_ver_frame[0] = kC5cSync2wUplinkMagic;
    bad_ver_frame[1] = static_cast<uint8_t>((bad_ver << 4U) | 0x01U);
    bad_ver_frame[2] = 7U;
    bad_ver_frame[3] = 3U;
    bad_ver_frame[4] = 2U;
    bad_ver_frame[5] = 'O';
    bad_ver_frame[6] = 'K';
    const uint16_t crc = Sync2WireCodec::crc16Ccitt(bad_ver_frame, kC5cSync2wFrameBytes - 2U);
    bad_ver_frame[kC5cSync2wFrameBytes - 2U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
    bad_ver_frame[kC5cSync2wFrameBytes - 1U] = static_cast<uint8_t>(crc & 0xFFU);
    Sync2wUplinkMeta bad_meta{};
    assert(!Sync2WireCodec::decodeUplinkFrame(bad_ver_frame, &bad_meta));
    assert(bad_meta.version == bad_ver && !bad_meta.crc_ok);
  }

  printf("PASS: test_control_command_4_layer_gate (ver=%u mismatch fail-fast verified)\n",
         static_cast<unsigned>(kC5cSync2wProtoVer));
}

// ---------------------------------------------------------------------------
// 2. 1 MB random @W/@B stream chaos test (5% CRC flips + 10% preempt restarts + dup + glitches)
// ---------------------------------------------------------------------------
static void test_1mb_chaos_uplink_and_downlink_recovery() {
  Sync2WireCodec codec;
  uint64_t t_us = 1000000ULL;
  codec.reset(t_us);

  XorShift32 rng;
  constexpr size_t kTargetBytes = 1048576U;  // Exact 1 MiB
  std::vector<uint8_t> expected_tx;
  expected_tx.reserve(kTargetBytes);

  // Build 1 MiB of realistic @W / @B framed lines mixed with pseudo-random ASCII/payload bytes
  char line_buf[128];
  uint32_t seq_idx = 0U;
  while (expected_tx.size() < kTargetBytes) {
    const uint32_t r = rng.next();
    const uint32_t cur_seq = seq_idx++;
    int n = 0;
    if ((r & 1U) == 0U) {
      n = snprintf(line_buf, sizeof(line_buf),
                   "@W,%lu,%02x%02x%02x%02x%02x%02x,%u,-%u,WPA2,CCMP,AP_%04lx*AA\n",
                   static_cast<unsigned long>(cur_seq),
                   static_cast<unsigned>((r >> 0U) & 0xFFU),
                   static_cast<unsigned>((r >> 8U) & 0xFFU),
                   static_cast<unsigned>((r >> 16U) & 0xFFU),
                   static_cast<unsigned>((r >> 24U) & 0xFFU),
                   static_cast<unsigned>(cur_seq & 0xFFU),
                   static_cast<unsigned>((cur_seq >> 8U) & 0xFFU),
                   static_cast<unsigned>(1U + (r % 165U)),
                   static_cast<unsigned>(30U + (r % 60U)),
                   static_cast<unsigned long>(r & 0xFFFFU));
    } else {
      n = snprintf(line_buf, sizeof(line_buf),
                   "@B,%lu,%02x%02x%02x%02x%02x%02x,1,-%u,01,004c,DEV_%04lx*55\n",
                   static_cast<unsigned long>(cur_seq),
                   static_cast<unsigned>((r >> 4U) & 0xFFU),
                   static_cast<unsigned>((r >> 12U) & 0xFFU),
                   static_cast<unsigned>((r >> 20U) & 0xFFU),
                   static_cast<unsigned>((r >> 24U) & 0xFFU),
                   static_cast<unsigned>(cur_seq & 0xFFU),
                   static_cast<unsigned>((cur_seq >> 4U) & 0xFFU),
                   static_cast<unsigned>(35U + (r % 55U)),
                   static_cast<unsigned long>(r & 0xFFFFU));
    }
    assert(n > 0);
    const size_t take = ((kTargetBytes - expected_tx.size()) < static_cast<size_t>(n))
                            ? (kTargetBytes - expected_tx.size())
                            : static_cast<size_t>(n);
    expected_tx.insert(expected_tx.end(),
                       reinterpret_cast<const uint8_t*>(line_buf),
                       reinterpret_cast<const uint8_t*>(line_buf) + take);
  }
  assert(expected_tx.size() == kTargetBytes);

  std::vector<uint8_t> received_tx;
  received_tx.reserve(kTargetBytes);
  std::vector<uint8_t> expected_rx;
  std::vector<uint8_t> received_rx;

  auto emitPulse = [&](uint32_t high_us, uint32_t low_us = 10U) -> Sync2wEdgeAction {
    (void)codec.onClockEdgeIsr(true, t_us);
    t_us += high_us;
    const Sync2wEdgeAction act = codec.onClockEdgeIsr(false, t_us);
    t_us += low_us;
    return act;
  };

  size_t tx_enqueued = 0U;
  uint8_t expected_tx_seq = 0U;
  uint8_t dl_seq = 0U;
  uint32_t injected_crc_flips = 0U;
  uint32_t injected_dl_restarts = 0U;
  uint32_t injected_dl_dups = 0U;
  uint32_t injected_coalesced = 0U;
  uint32_t frame_iters = 0U;

  while (received_tx.size() < kTargetBytes) {
    // Continuously feed random chunk sizes into TX ring
    while (tx_enqueued < kTargetBytes) {
      const size_t want = 1U + (rng.next() % 180U);
      const size_t chunk = ((kTargetBytes - tx_enqueued) < want) ? (kTargetBytes - tx_enqueued) : want;
      if (!codec.enqueueTxAtomic(expected_tx.data() + tx_enqueued, chunk)) {
        break;
      }
      tx_enqueued += chunk;
    }

    // Periodically inject high-speed coalesced rising edges (including >3000us total multi-edge
    // burst where repeated rising edges keep refreshing rise_us_, never mis-triggering EXIT/ACK)
    if ((frame_iters % 47U) == 0U) {
      assert(codec.onClockEdgeIsr(true, t_us) == Sync2wEdgeAction::None);
      for (int burst = 0; burst < 7; ++burst) {
        t_us += 500U;
        assert(codec.onClockEdgeIsr(true, t_us) == Sync2wEdgeAction::None);
        injected_coalesced++;
      }
      t_us += 220U;
      // Falling edge after tainted burst -> MUST return None (neither ACK nor EXIT_TO_UART!)
      assert(codec.onClockEdgeIsr(false, t_us) == Sync2wEdgeAction::None);
      assert(codec.state() == Sync2wState::UplinkSpi);
      t_us += 20U;
    }

    // Periodically interleave full-duplex downlink frames (0B heartbeat + random 1..48B, 10% preempt)
    if ((frame_iters % 83U) == 0U) {
      const size_t dl_len = ((frame_iters % 415U) == 0U) ? 0U : (1U + (rng.next() % 48U));
      uint8_t dl_payload[64];
      for (size_t i = 0U; i < dl_len; ++i) {
        dl_payload[i] = static_cast<uint8_t>(rng.next() & 0xFFU);
      }
      uint8_t dl_wire[kC5cSync2wMaxDlFrameBytes];
      const uint8_t this_seq = dl_seq++;
      const size_t dl_flen =
          Sync2WireCodec::encodeDownlinkFrame(this_seq, dl_payload, dl_len, dl_wire, sizeof(dl_wire));
      assert(dl_flen == 5U + dl_len);

      // 10% chance of OS preemption mid-downlink requiring RESTART_DOWNLINK (560 us)
      const bool do_preempt = ((rng.next() % 10U) == 0U);
      assert(emitPulse(560U, 20U) == Sync2wEdgeAction::EnterDownlink);
      if (do_preempt) {
        for (size_t i = 0U; i < 3U && i < dl_flen; ++i) {
          for (int b = 7; b >= 0; --b) {
            assert(emitPulse(((dl_wire[i] >> b) & 1U) ? 38U : 8U, 8U) == Sync2wEdgeAction::None);
          }
        }
        // OS preempted pulse (135 us) inside v2 dead band (116..159 us) -> taints frame
        assert(emitPulse(135U, 12U) == Sync2wEdgeAction::None);
        // Host detects preemption via perf_counter_ns & sends RESTART_DOWNLINK (560 us)
        assert(emitPulse(560U, 20U) == Sync2wEdgeAction::None);
        injected_dl_restarts++;
      }

      // Exercise widened v2 downlink jitter tolerances across real stream (2..22 us & 26..115 us)
      const uint32_t bit0_w = 2U + (rng.next() % 21U);   // 2..22 us
      const uint32_t bit1_w = 26U + (rng.next() % 90U);  // 26..115 us
      for (size_t i = 0U; i < dl_flen; ++i) {
        for (int b = 7; b >= 0; --b) {
          assert(emitPulse(((dl_wire[i] >> b) & 1U) ? bit1_w : bit0_w, 8U) == Sync2wEdgeAction::None);
        }
      }
      assert(emitPulse(220U, 20U) == Sync2wEdgeAction::ReloadTxFrame);
      assert(codec.hasRxAckSeq() && codec.lastRxAckSeq() == this_seq);

      expected_rx.insert(expected_rx.end(), dl_payload, dl_payload + dl_len);
      int rb = -1;
      while ((rb = codec.dequeueRxByte()) >= 0) {
        received_rx.push_back(static_cast<uint8_t>(rb));
      }

      // Occasionally simulate missed uplink ACK by resending exact same dl_seq -> must dedup!
      if ((frame_iters % 332U) == 0U) {
        assert(emitPulse(560U, 20U) == Sync2wEdgeAction::EnterDownlink);
        for (size_t i = 0U; i < dl_flen; ++i) {
          for (int b = 7; b >= 0; --b) {
            assert(emitPulse(((dl_wire[i] >> b) & 1U) ? 38U : 8U, 8U) == Sync2wEdgeAction::None);
          }
        }
        assert(emitPulse(220U, 20U) == Sync2wEdgeAction::ReloadTxFrame);
        assert(codec.dequeueRxByte() == -1);  // Idempotent: 0 duplicate bytes written
        Sync2wUplinkMeta dup_meta{};
        assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &dup_meta));
        assert((dup_meta.flags & kSync2wFlagDlDup) != 0U);
        assert(dup_meta.rx_ack_seq == this_seq);
        injected_dl_dups++;
      }
    }

    // Read 64B uplink frame off GPSPI2 hardware buffer
    uint8_t wire[kC5cSync2wFrameBytes];
    memcpy(wire, codec.activeTxFrame(), sizeof(wire));

    // Simulate 8 normal SPI clock pulses (<110 us) to verify short pulses stay ignored
    for (int c = 0; c < 8; ++c) {
      assert(emitPulse(4U, 4U) == Sync2wEdgeAction::None);
    }
    t_us += 16U;

    // Inject 5% random bit-flip channel corruption on uplink frame (including byte 0 magic flips)
    const bool flip = ((rng.next() % 20U) == 0U);
    if (flip && wire[0] == kC5cSync2wUplinkMagic) {
      const size_t byte_pos = rng.next() % kC5cSync2wFrameBytes;
      if (byte_pos == 0U) {
        wire[0] = 0xA4U;  // Corrupt magic byte to non-zero invalid value
      } else {
        wire[byte_pos] ^= static_cast<uint8_t>(1U << (rng.next() & 7U));
      }
      injected_crc_flips++;
    }

    Sync2wUplinkMeta meta{};
    const bool ok = Sync2WireCodec::decodeUplinkFrame(wire, &meta);
    if (!ok) {
      // CRC error -> host issues NAK_RETRY (1150 us); tx_seq must NOT advance!
      assert(emitPulse(1150U, 20U) == Sync2wEdgeAction::ReloadTxFrame);
      assert(codec.currentTxSeq() == expected_tx_seq);
      frame_iters++;
      continue;
    }

    if (!meta.is_empty_fast && meta.payload_len > 0U) {
      assert(meta.version == 2U);
      assert(meta.tx_seq == expected_tx_seq);
      received_tx.insert(received_tx.end(), wire + 5U, wire + 5U + meta.payload_len);
      expected_tx_seq = static_cast<uint8_t>(expected_tx_seq + 1U);
      // SYNC-2W v2 dual-pulse ACK_DATA (2x 160..340 us, low gap 15..250 us)
      const uint32_t gap_us = 15U + (rng.next() % 236U);  // 15..250 us inclusive
      assert(emitPulse(210U, gap_us) == Sync2wEdgeAction::ReloadTxFrame);
      assert(codec.isDataAckArmed());
      assert(emitPulse(210U, 20U) == Sync2wEdgeAction::ReloadTxFrame);
      assert(!codec.isDataAckArmed());
    } else {
      // Empty 0x00 and ACK-only frames stay single-pulse ACK
      assert(emitPulse(210U, 20U) == Sync2wEdgeAction::ReloadTxFrame);
    }
    frame_iters++;
  }

  assert(received_tx == expected_tx);
  assert(received_rx == expected_rx);
  assert(injected_crc_flips > 700U);
  assert(codec.txFramesRetried() == injected_crc_flips);
  assert(injected_dl_restarts >= 10U);
  assert(codec.dlRestarts() == injected_dl_restarts);
  assert(injected_dl_dups >= 20U);
  assert(codec.dlFramesDup() == injected_dl_dups);
  assert(codec.coalescedGlitches() == injected_coalesced);
  assert(codec.dlFramesErr() == 0U);

  printf("PASS: test_1mb_chaos_uplink_and_downlink_recovery (1MiB exact, crc_flips=%u, dl_restarts=%u, dl_dups=%u)\n",
         static_cast<unsigned>(injected_crc_flips),
         static_cast<unsigned>(injected_dl_restarts),
         static_cast<unsigned>(injected_dl_dups));
}

// ---------------------------------------------------------------------------
// 3. Fast empty 0x00 shortcut, ISR-only synchronous reload (0 async loop reload) & DL malformed
// ---------------------------------------------------------------------------
static void test_fast_empty_prime_guard_and_backpressure() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());
  const int reloads_on_enter = hal.sync2w_reload_calls_;
  assert(reloads_on_enter == 1);

  Sync2WireCodec& codec = hal.sync2w_codec_;
  uint64_t t_us = hal.sync2w_now_us_ + 1000ULL;

  // Empty TX ring -> 0x00 fast-empty frame
  assert(codec.activeFrameIsEmpty());
  assert(codec.activeTxFrame()[0] == 0x00U);
  Sync2wUplinkMeta empty_meta{};
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &empty_meta));
  assert(empty_meta.is_empty_fast);

  // TX atomic backpressure: oversized write must fail without writing partial bytes
  uint8_t big[kC5cSync2wTxRingCap + 1U];
  memset(big, 'X', sizeof(big));
  assert(!codec.enqueueTxAtomic(big, sizeof(big)));
  assert(codec.txAvailable() == 0U);

  // Enqueue 10 bytes via writeLinePort + pollSync2w: MUST NOT asynchronously reload GPSPI2!
  const char msg_str[11] = "HELLO_S2W\n";
  assert(hal.writeLinePort(kPortUart1, msg_str, 10U));
  hal.now_ms_ += 5U;
  assert(!hal.pollSync2w(hal.now_ms_));
  assert(hal.sync2w_reload_calls_ == reloads_on_enter);  // Strictly 0 main-loop async reloads!
  assert(codec.activeFrameIsEmpty());                    // Still 0x00 until ISR falling edge

  auto emitPulse = [&](uint32_t high_us, uint32_t low_us = 20U) -> Sync2wEdgeAction {
    (void)hal.sync2wClockEdge(true, t_us);
    t_us += high_us;
    const Sync2wEdgeAction act = hal.sync2wClockEdge(false, t_us);
    t_us += low_us;
    return act;
  };

  // Host clocks 8-bit 0x00 empty shortcut and emits single-pulse ACK -> ISR synchronously loads 10B!
  for (int b = 0; b < 8; ++b) {
    uint8_t bit = 1U;
    (void)hal.sync2wClockEdge(true, t_us, &bit);
    assert(bit == 0U);
    t_us += 4U;
    (void)hal.sync2wClockEdge(false, t_us);
    t_us += 4U;
  }
  t_us += 16U;
  assert(emitPulse(210U) == Sync2wEdgeAction::ReloadTxFrame);
  assert(hal.sync2w_reload_calls_ == reloads_on_enter + 1);
  assert(!codec.activeFrameIsEmpty() && codec.activeFrameHasData());
  assert(!codec.activeFrameWasClocked());

  Sync2wUplinkMeta meta{};
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert(!meta.is_empty_fast && meta.version == 2U && meta.payload_len == 10U);
  assert(memcmp(codec.activeTxFrame() + 5U, msg_str, 10U) == 0);

  // Unclocked data frame receiving ACK pulse MUST neither arm data_ack_armed_ nor advance tx_seq_
  assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
  assert(!codec.isDataAckArmed());
  assert(codec.currentTxSeq() == 0U);
  assert(codec.txFramesAcked() == 0U);
  assert(memcmp(codec.activeTxFrame() + 5U, msg_str, 10U) == 0);

  // Downlink malformed boundary checks (oversize >=70B, short <5B, unaligned bits, bad magic,
  // and v2 dead-band pulses 1us / 24us / 135us followed by COMMIT without RESTART)
  auto sendRawDlBits = [&](const uint8_t* bytes, size_t nbytes, size_t extra_zero_bits = 0U) {
    assert(emitPulse(560U) == Sync2wEdgeAction::EnterDownlink);
    for (size_t i = 0U; i < nbytes; ++i) {
      for (int b = 7; b >= 0; --b) {
        assert(emitPulse(((bytes[i] >> b) & 1U) ? 38U : 8U, 10U) == Sync2wEdgeAction::None);
      }
    }
    for (size_t e = 0U; e < extra_zero_bits; ++e) {
      assert(emitPulse(8U, 10U) == Sync2wEdgeAction::None);
    }
    assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
  };

  uint32_t expected_dl_errs = 0U;
  // (a) Oversized 100-byte downlink frame (>69B max)
  uint8_t oversize_dl[100];
  memset(oversize_dl, 0xAA, sizeof(oversize_dl));
  oversize_dl[0] = kC5cSync2wDownlinkMagic;
  sendRawDlBits(oversize_dl, sizeof(oversize_dl));
  expected_dl_errs++;
  assert(codec.dlFramesErr() == expected_dl_errs && codec.rxAvailable() == 0U);

  // (b) Short 4-byte frame (<40 bits / <5 bytes)
  const uint8_t short_dl[4] = {0x5AU, 0x01U, 0x00U, 0x00U};
  sendRawDlBits(short_dl, sizeof(short_dl));
  expected_dl_errs++;
  assert(codec.dlFramesErr() == expected_dl_errs && codec.rxAvailable() == 0U);

  // (c) Non-byte-aligned frame (5 bytes + 3 trailing bits = 43 bits)
  uint8_t valid_0b[kC5cSync2wMaxDlFrameBytes];
  const size_t valid_0b_len = Sync2WireCodec::encodeDownlinkFrame(1U, nullptr, 0U, valid_0b, sizeof(valid_0b));
  assert(valid_0b_len == 5U);
  sendRawDlBits(valid_0b, valid_0b_len, 3U);
  expected_dl_errs++;
  assert(codec.dlFramesErr() == expected_dl_errs && !codec.hasRxAckSeq());

  // (d) Valid CRC16-CCITT over wrong magic byte (0x5B != 0x5A)
  uint8_t bad_magic[6] = {0x5BU, 0x02U, 0x01U, 'Z', 0x00U, 0x00U};
  const uint16_t bm_crc = Sync2WireCodec::crc16Ccitt(bad_magic, 4U);
  bad_magic[4] = static_cast<uint8_t>((bm_crc >> 8U) & 0xFFU);
  bad_magic[5] = static_cast<uint8_t>(bm_crc & 0xFFU);
  sendRawDlBits(bad_magic, sizeof(bad_magic));
  expected_dl_errs++;
  assert(codec.dlFramesErr() == expected_dl_errs && codec.rxAvailable() == 0U);

  // (e) Dead-band pulses (1us below DlBit0, 24us between DlBit0/1, 135us above DlBit1) -> rejected
  for (uint32_t dead_us : {1U, 24U, 135U}) {
    assert(emitPulse(560U) == Sync2wEdgeAction::EnterDownlink);
    for (size_t i = 0U; i < valid_0b_len; ++i) {
      for (int b = 7; b >= 0; --b) {
        assert(emitPulse(((valid_0b[i] >> b) & 1U) ? 38U : 8U, 10U) == Sync2wEdgeAction::None);
      }
    }
    assert(emitPulse(dead_us, 10U) == Sync2wEdgeAction::None);
    assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
    expected_dl_errs++;
    assert(codec.dlFramesErr() == expected_dl_errs && !codec.hasRxAckSeq());
  }

  // (f) Downlink bad CRC must set FLAG_DL_ERR without updating rx_ack_seq or writing RX ring
  uint8_t dl_bad[kC5cSync2wMaxDlFrameBytes];
  const uint8_t p[4] = {'T', 'E', 'S', 'T'};
  const size_t flen = Sync2WireCodec::encodeDownlinkFrame(7U, p, 4U, dl_bad, sizeof(dl_bad));
  dl_bad[flen - 1U] ^= 0xFFU;
  sendRawDlBits(dl_bad, flen);
  expected_dl_errs++;
  assert(codec.rxAvailable() == 0U);
  assert(!codec.hasRxAckSeq());
  assert(codec.dlFramesErr() == expected_dl_errs);
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert((meta.flags & kSync2wFlagDlErr) != 0U);
  // Original un-ACKed TX data frame must still be intact (piggybacked error flag)
  assert(meta.payload_len == 10U);
  assert(memcmp(codec.activeTxFrame() + 5U, msg_str, 10U) == 0);

  // (g) Widened v2 downlink legal extremes: DlBit0={2us, 22us}, DlBit1={26us, 115us} MUST succeed!
  uint8_t dl_ext[kC5cSync2wMaxDlFrameBytes];
  const uint8_t ext_payload[2] = {0xA5U, 0x5AU};
  const size_t ext_len = Sync2WireCodec::encodeDownlinkFrame(9U, ext_payload, 2U, dl_ext, sizeof(dl_ext));
  assert(emitPulse(560U) == Sync2wEdgeAction::EnterDownlink);
  size_t bit_idx = 0U;
  for (size_t i = 0U; i < ext_len; ++i) {
    for (int b = 7; b >= 0; --b) {
      const bool one = ((dl_ext[i] >> b) & 1U) != 0U;
      const uint32_t w = one ? ((bit_idx & 1U) ? 115U : 26U) : ((bit_idx & 1U) ? 22U : 2U);
      assert(emitPulse(w, 10U) == Sync2wEdgeAction::None);
      bit_idx++;
    }
  }
  assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
  assert(codec.dlFramesErr() == expected_dl_errs);
  assert(codec.hasRxAckSeq() && codec.lastRxAckSeq() == 9U);
  assert(codec.rxAvailable() == 2U);
  assert(hal.sync2wReadRxByte() == 0xA5);
  assert(hal.sync2wReadRxByte() == 0x5A);

  printf("PASS: test_fast_empty_prime_guard_and_backpressure\n");
}

// ---------------------------------------------------------------------------
// 3B. 512B RX_FULL backpressure watermark, atomic whole-frame rejection & drain recovery
// ---------------------------------------------------------------------------
static void test_512b_rx_full_backpressure_and_drain_recovery() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());

  Sync2WireCodec& codec = hal.sync2w_codec_;
  Sync2wHostSim sim(hal, engine);

  // Fill 7 x 64B = 448B (64B free -> RX_FULL NOT set yet), then 1B -> 449B (63B free < 64B -> RX_FULL set!),
  // then 63B -> exact 512B full!
  std::vector<uint8_t> expected_stream;
  uint8_t blk[64];
  for (uint8_t seq = 0U; seq < 7U; ++seq) {
    for (size_t i = 0U; i < 64U; ++i) {
      blk[i] = static_cast<uint8_t>((seq * 37U + i) & 0xFFU);
    }
    (void)sim.sendDownlinkBytes(blk, 64U, false, true, seq);
    expected_stream.insert(expected_stream.end(), blk, blk + 64U);
    assert(codec.lastRxAckSeq() == seq);
  }
  assert(codec.rxAvailable() == 448U && codec.rxFreeSpace() == 64U);
  Sync2wUplinkMeta meta{};
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert((meta.flags & kSync2wFlagRxFull) == 0U);

  // 1-byte frame drops free space to 63B (< kC5cSync2wMaxDlPayload=64B) -> RX_FULL watermark asserts
  const uint8_t one_b = 0xEEU;
  (void)sim.sendDownlinkBytes(&one_b, 1U, false, true, 7U);
  expected_stream.push_back(one_b);
  assert(codec.rxAvailable() == 449U && codec.rxFreeSpace() == 63U);
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert((meta.flags & kSync2wFlagRxFull) != 0U);

  // 63-byte frame still fits atomically to reach exact 512B capacity
  for (size_t i = 0U; i < 63U; ++i) blk[i] = static_cast<uint8_t>(0x80U + i);
  (void)sim.sendDownlinkBytes(blk, 63U, false, true, 8U);
  expected_stream.insert(expected_stream.end(), blk, blk + 63U);
  assert(codec.rxAvailable() == kC5cSync2wRxRingCap && codec.rxFreeSpace() == 0U);
  assert(codec.lastRxAckSeq() == 8U);
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert((meta.flags & kSync2wFlagRxFull) != 0U);

  // While 512B full, new seq=9 (both 16B and 1B) MUST be rejected atomically without advancing rx_ack_seq
  for (size_t i = 0U; i < 16U; ++i) blk[i] = static_cast<uint8_t>(0xC0U + i);
  (void)sim.sendDownlinkBytes(blk, 16U, false, true, 9U);
  assert(codec.lastRxAckSeq() == 8U);
  assert(codec.rxAvailable() == kC5cSync2wRxRingCap);
  assert(codec.dlFramesErr() == 0U && codec.dlFramesDup() == 0U);

  (void)sim.sendDownlinkBytes(blk, 1U, false, true, 9U);
  assert(codec.lastRxAckSeq() == 8U);
  assert(codec.rxAvailable() == kC5cSync2wRxRingCap);

  // Drain 100 bytes from RX ring -> free space becomes 100B (>=64B), clearing RX_FULL on next ACK/retry
  std::vector<uint8_t> drained;
  for (size_t i = 0U; i < 100U; ++i) {
    const int b = hal.sync2wReadRxByte();
    assert(b >= 0);
    drained.push_back(static_cast<uint8_t>(b));
  }
  assert(codec.rxFreeSpace() == 100U);

  // Host retries exact same seq=9 (16B): now accepted cleanly, rx_ack_seq advances to 9, RX_FULL cleared!
  (void)sim.sendDownlinkBytes(blk, 16U, false, true, 9U);
  expected_stream.insert(expected_stream.end(), blk, blk + 16U);
  assert(codec.lastRxAckSeq() == 9U);
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert((meta.flags & kSync2wFlagRxFull) == 0U);

  int rem = -1;
  while ((rem = hal.sync2wReadRxByte()) >= 0) {
    drained.push_back(static_cast<uint8_t>(rem));
  }
  assert(drained == expected_stream);
  printf("PASS: test_512b_rx_full_backpressure_and_drain_recovery (512B exact)\n");
}

// ---------------------------------------------------------------------------
// 3C. 512-bit all-phase preemption stretch sweep (ACK-window 220us & >=3000us RESYNC)
// ---------------------------------------------------------------------------
static void test_512bit_all_phase_preemption_stretch_sweep() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());

  Sync2WireCodec& codec = hal.sync2w_codec_;
  Sync2wHostSim sim(hal, engine);

  // Sweep EVERY bit phase 0..511 across both hazardous OS preemption stretch durations:
  //   mode 0: 220 us clock-HIGH stretch landing right inside ACK window (160..340 us)
  //   mode 1: 4500 us clock-HIGH stretch landing inside >=3000 us window (must RESYNC, never EXIT!)
  for (int mode = 0; mode < 2; ++mode) {
    const uint32_t stretch_us = (mode == 0) ? 220U : 4500U;
    for (size_t phase = 0U; phase < 512U; ++phase) {
      uint8_t payload[kC5cSync2wMaxTxPayload];
      for (size_t i = 0U; i < sizeof(payload); ++i) {
        payload[i] = static_cast<uint8_t>(((phase * 131U) + i * 17U + (mode * 97U)) ^ 0x5AU);
      }
      const uint8_t want_seq = codec.currentTxSeq();
      assert(hal.writeRawBytes(kPortUart1, payload, sizeof(payload)));

      // Prime frame from empty 0x00 via single-pulse ACK
      assert(codec.activeFrameIsEmpty());
      assert(sim.emitPulse(210U, 20U) == Sync2wEdgeAction::ReloadTxFrame);
      assert(codec.activeFrameHasData() && codec.currentTxSeq() == want_seq);

      // Clock bits 0..(phase-1) normally (4us high / 4us low)
      for (size_t b = 0U; b < phase; ++b) {
        uint8_t dummy = 0U;
        (void)hal.sync2wClockEdge(true, sim.t_us, &dummy);
        sim.t_us += 4U;
        assert(hal.sync2wClockEdge(false, sim.t_us) == Sync2wEdgeAction::None);
        sim.t_us += 4U;
      }

      // Inject OS preemption on bit `phase` HIGH pulse!
      uint8_t stretched_bit = 0U;
      (void)hal.sync2wClockEdge(true, sim.t_us, &stretched_bit);
      sim.t_us += stretch_us;
      const Sync2wEdgeAction act = hal.sync2wClockEdge(false, sim.t_us);
      // Both 220us (first pulse of dual-ACK -> reloads bit 0) and 4500us (single RESYNC -> reloads bit 0)
      // MUST reload original frame at bit 0, keep link active, and NEVER advance tx_seq_!
      assert(act == Sync2wEdgeAction::ReloadTxFrame);
      assert(hal.isSync2wActive() && !codec.isExitRequested());
      assert(codec.state() == Sync2wState::UplinkSpi);
      assert(codec.currentTxSeq() == want_seq);

      // Wait >250us (300us) so any armed first-pulse expires; verify re-reading directly from bit 0
      // shifts out the intact 0xA5 data frame (NEVER a depleted 0x00 false-empty frame!)
      sim.t_us += 300U;
      uint8_t recovered[kC5cSync2wFrameBytes]{};
      sim.clockReadBytes(recovered, sizeof(recovered));
      Sync2wUplinkMeta meta{};
      assert(Sync2WireCodec::decodeUplinkFrame(recovered, &meta));
      assert(!meta.is_empty_fast && meta.version == 2U);
      assert(meta.tx_seq == want_seq && meta.payload_len == sizeof(payload));
      assert(memcmp(recovered + 5U, payload, sizeof(payload)) == 0);

      // Also verify dual-pulse ACK_DATA low-gap boundary rejection (<15us and >250us) on phases 0 & 511
      if (phase == 0U || phase == 511U) {
        const uint32_t bad_gap = (phase == 0U) ? 14U : 251U;
        assert(sim.emitPulse(210U, bad_gap) == Sync2wEdgeAction::ReloadTxFrame);
        assert(codec.isDataAckArmed());
        // Out-of-window second pulse must NOT advance tx_seq_ AND must NOT re-arm!
        assert(sim.emitPulse(210U, 20U) == Sync2wEdgeAction::ReloadTxFrame);
        assert(!codec.isDataAckArmed());
        assert(codec.currentTxSeq() == want_seq);
        // Re-read intact frame from bit 0
        sim.clockReadBytes(recovered, sizeof(recovered));
        assert(Sync2WireCodec::decodeUplinkFrame(recovered, &meta));
        assert(meta.tx_seq == want_seq && memcmp(recovered + 5U, payload, sizeof(payload)) == 0);
      }

      // Commit with exact legal boundary gaps (15us on even phases, 250us on odd phases)
      const uint32_t good_gap = ((phase & 1U) == 0U) ? 15U : 250U;
      sim.emitDualAckData(210U, good_gap, 20U);
      assert(codec.currentTxSeq() == static_cast<uint8_t>(want_seq + 1U));
    }
  }
  printf("PASS: test_512bit_all_phase_preemption_stretch_sweep (2x 512 phases = 1024 stretches, 0 loss)\n");
}

// ---------------------------------------------------------------------------
// 3D. Cache-disabled concurrent >=2000 GPIO edges stress test (0 FIFO tearing, 0 race)
// ---------------------------------------------------------------------------
static void test_cache_disabled_concurrent_2000_edges() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  CompanionEngine engine(hal, hal, hal);
  engine.begin();
  feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());

  constexpr size_t kTotalTxLines = 36U;
  std::string expected_uplink;
  std::vector<std::string> lines;
  for (size_t i = 0U; i < kTotalTxLines; ++i) {
    char buf[96];
    snprintf(buf, sizeof(buf), "@W,%zu,AA:BB:CC:DD:EE:%02X,36,-55,WPA2,CCMP,CONC_%03zu*00\n",
             i + 1U, static_cast<unsigned>(i & 0xFFU), i);
    lines.emplace_back(buf);
    expected_uplink += lines.back();
  }

  std::string expected_downlink;
  for (size_t i = 0U; i < 8U; ++i) {
    char buf[32];
    snprintf(buf, sizeof(buf), "#PING_%02zu\n", i);
    expected_downlink += buf;
  }

  std::atomic<bool> producer_done{false};
  std::atomic<uint32_t> total_isr_edges{0U};
  std::string captured_uplink;
  std::string captured_downlink;

  // Main-loop / NVS Flash-write thread: toggles cache_disabled window while concurrently
  // enqueueing TX lines, draining RX bytes, and polling watchdog (MUST emit 0 async reloads!)
  std::thread main_loop_thread([&]() {
    size_t idx = 0U;
    uint32_t iter = 0U;
    while (idx < lines.size()) {
      hal.sync2w_cache_disabled_.store((iter & 1U) == 0U, std::memory_order_release);
      if (hal.writeLinePort(kPortUart1, lines[idx].data(), lines[idx].size())) {
        idx++;
      }
      int rb = -1;
      while ((rb = hal.sync2wReadRxByte()) >= 0) {
        captured_downlink.push_back(static_cast<char>(rb));
      }
      (void)hal.pollSync2w(hal.now_ms_);
      iter++;
      std::this_thread::yield();
    }
    hal.sync2w_cache_disabled_.store(true, std::memory_order_release);
    producer_done.store(true, std::memory_order_release);
  });

  // GPIO6 ISR thread: drives >2000 clock & control edges while cache is disabled, verifying
  // 0 torn frames (0 CRC failures!) despite concurrent main-loop enqueueTxAtomic() calls.
  std::thread isr_thread([&]() {
    uint64_t t_us = hal.sync2w_now_us_ + 1000ULL;
    uint8_t expected_tx_seq = 0U;
    uint8_t dl_seq = 0U;
    size_t dl_off = 0U;

    auto edge = [&](bool high, uint32_t dt_us, uint8_t* bit_out = nullptr) -> Sync2wEdgeAction {
      const Sync2wEdgeAction a = hal.sync2wClockEdge(high, t_us, bit_out);
      t_us += dt_us;
      total_isr_edges.fetch_add(1U, std::memory_order_relaxed);
      return a;
    };

    while (captured_uplink.size() < expected_uplink.size() ||
           dl_off < expected_downlink.size() ||
           total_isr_edges.load(std::memory_order_relaxed) < 2400U) {
      // Interleave a downlink frame while cache is disabled
      if (dl_off < expected_downlink.size()) {
        const size_t rem = expected_downlink.size() - dl_off;
        const size_t chunk = (rem > 12U) ? 12U : rem;
        uint8_t dl_frame[kC5cSync2wMaxDlFrameBytes];
        const size_t flen = Sync2WireCodec::encodeDownlinkFrame(
            dl_seq++,
            reinterpret_cast<const uint8_t*>(expected_downlink.data() + dl_off),
            chunk,
            dl_frame,
            sizeof(dl_frame));
        (void)edge(true, 560U);
        (void)edge(false, 20U);
        for (size_t i = 0U; i < flen; ++i) {
          for (int b = 7; b >= 0; --b) {
            const uint32_t pw = ((dl_frame[i] >> b) & 1U) ? 38U : 8U;
            (void)edge(true, pw);
            (void)edge(false, 10U);
          }
        }
        (void)edge(true, 220U);
        (void)edge(false, 20U);
        dl_off += chunk;
      }

      // Clock byte 0 from simulated GPSPI2 FIFO
      uint8_t wire[kC5cSync2wFrameBytes]{};
      for (int b = 7; b >= 0; --b) {
        uint8_t bit = 0U;
        (void)edge(true, 4U, &bit);
        (void)edge(false, 4U);
        wire[0] = static_cast<uint8_t>((wire[0] << 1U) | (bit & 1U));
      }

      if (wire[0] == kC5cSync2wEmptyMagic) {
        t_us += 12U;
        (void)edge(true, 210U);
        (void)edge(false, 20U);
        if (producer_done.load(std::memory_order_acquire) &&
            captured_uplink.size() >= expected_uplink.size() &&
            total_isr_edges.load(std::memory_order_relaxed) >= 2400U) {
          break;
        }
        std::this_thread::yield();
        continue;
      }

      // Clock remaining 63 bytes (with yields mid-frame to maximize main-loop concurrency!)
      for (size_t i = 1U; i < kC5cSync2wFrameBytes; ++i) {
        if (i == 16U || i == 32U) {
          std::this_thread::yield();
        }
        uint8_t val = 0U;
        for (int b = 7; b >= 0; --b) {
          uint8_t bit = 0U;
          (void)edge(true, 4U, &bit);
          (void)edge(false, 4U);
          val = static_cast<uint8_t>((val << 1U) | (bit & 1U));
        }
        wire[i] = val;
      }
      t_us += 12U;

      // Single-source ISR reload guarantees ZERO FIFO tearing (0 CRC failures!)
      Sync2wUplinkMeta meta{};
      const bool crc_ok = Sync2WireCodec::decodeUplinkFrame(wire, &meta);
      assert(crc_ok && meta.version == 2U);
      if (meta.payload_len > 0U) {
        assert(meta.tx_seq == expected_tx_seq);
        captured_uplink.append(reinterpret_cast<const char*>(wire + 5U), meta.payload_len);
        expected_tx_seq = static_cast<uint8_t>(expected_tx_seq + 1U);
        // Dual-pulse ACK_DATA
        (void)edge(true, 210U);
        (void)edge(false, 40U);
        (void)edge(true, 210U);
        (void)edge(false, 20U);
      } else {
        (void)edge(true, 210U);
        (void)edge(false, 20U);
      }
    }
  });

  main_loop_thread.join();
  isr_thread.join();
  hal.sync2w_cache_disabled_.store(false, std::memory_order_release);

  int rb = -1;
  while ((rb = hal.sync2wReadRxByte()) >= 0) {
    captured_downlink.push_back(static_cast<char>(rb));
  }

  assert(captured_uplink == expected_uplink);
  assert(captured_downlink == expected_downlink);
  assert(total_isr_edges.load() >= 2000U);
  assert(hal.sync2w_cache_off_edges_.load() >= 2000U);
  printf("PASS: test_cache_disabled_concurrent_2000_edges (total_edges=%u, cache_off_edges=%u, 0 torn frames)\n",
         static_cast<unsigned>(total_isr_edges.load()),
         static_cast<unsigned>(hal.sync2w_cache_off_edges_.load()));
}

// ---------------------------------------------------------------------------
// 4. Triple exit back to 115200 UART1 + QUIET_HIZ (3x >=3000us pulse, soft cmd, 30s watchdog)
// ---------------------------------------------------------------------------
static void test_triple_exit_to_quiet_hiz() {
  // 4A: 3 consecutive >=3000 us pulses (low gap 40..2000 us) exit; single/double >=3000 us RESYNC
  {
    MockHal hal;
    hal.sync2w_supported_ = true;
    CompanionEngine engine(hal, hal, hal);
    engine.begin();

    feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
    assert(hal.isSync2wActive());

    Sync2wHostSim sim(hal, engine);
    sim.sendDownlinkStr("#HELLO\n");
    assert(engine.activeSessionProtocol() == ProtocolId::Quartermaster);

    // Single >=3000 us pulse (4500 us) -> MUST lossless RESYNC, NEVER exit!
    assert(sim.emitPulse(4500U, 100U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(!hal.sync2w_codec_.isExitRequested() && hal.sync2w_isr_hiz_calls_ == 0);
    engine.tick();
    assert(hal.isSync2wActive());
    // Break streak with a short pulse, then verify 2 consecutive >=3000 us pulses also only RESYNC
    (void)sim.emitPulse(10U, 50U);
    assert(sim.emitPulse(4500U, 100U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(sim.emitPulse(4500U, 100U) == Sync2wEdgeAction::ReloadTxFrame);
    (void)sim.emitPulse(10U, 50U);
    assert(hal.isSync2wActive() && hal.sync2w_isr_hiz_calls_ == 0);

    // Out-of-window low gaps (39 us < 40 us, or 2001 us > 2000 us) MUST NOT trigger EXIT_TO_UART
    (void)sim.emitPulse(4500U, 39U);
    (void)sim.emitPulse(4500U, 39U);
    (void)sim.emitPulse(4500U, 100U);
    assert(hal.isSync2wActive() && hal.sync2w_isr_hiz_calls_ == 0);
    (void)sim.emitPulse(10U, 50U);

    (void)sim.emitPulse(4500U, 100U);
    (void)sim.emitPulse(4500U, 2001U);
    (void)sim.emitPulse(4500U, 100U);
    assert(hal.isSync2wActive() && hal.sync2w_isr_hiz_calls_ == 0);
    (void)sim.emitPulse(10U, 50U);

    // Dirty (coalesced rising edges) >=3000 us pulse followed by 2 clean >=3000 us pulses
    // MUST set streak=0 on the dirty pulse (only 2 clean pulses counted -> RESYNC, NOT ExitToUart!)
    (void)hal.sync2wClockEdge(true, sim.t_us);
    sim.t_us += 10U;
    (void)hal.sync2wClockEdge(true, sim.t_us);  // Coalesced glitch taints pulse
    sim.t_us += 4500U;
    assert(hal.sync2wClockEdge(false, sim.t_us) == Sync2wEdgeAction::ReloadTxFrame);
    assert(hal.sync2w_codec_.exitPulseStreak() == 0U);
    sim.t_us += 100U;
    assert(sim.emitPulse(4500U, 100U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(sim.emitPulse(4500U, 100U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(hal.isSync2wActive() && hal.sync2w_isr_hiz_calls_ == 0);
    (void)sim.emitPulse(10U, 50U);

    // Exact legal boundary gaps (gap1 = 40 us, gap2 = 2000 us) with 3x >=3000 us pulses -> EXIT_TO_UART!
    assert(sim.emitPulse(4500U, 40U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(sim.emitPulse(3000U, 2000U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(sim.emitPulse(3000U, 20U) == Sync2wEdgeAction::ExitToUart);
    assert(hal.sync2w_isr_hiz_calls_ == 1);
    assert(hal.sync2w_codec_.isExitRequested());
    engine.tick();
    assert(!hal.isSync2wActive());
    assert(!hal.isUartTxAttached());  // Returned to QUIET_HIZ
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
    assert(engine.activeSessionProtocol() == ProtocolId::None);

    // Re-enter SYNC-2W, verify 2999 us breaks streak, enter DownlinkPwm mid-frame, then 3x 3000 us exits
    feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
    assert(hal.isSync2wActive());
    sim.t_us = static_cast<uint64_t>(hal.now_ms_) * 1000ULL + 1000ULL;
    (void)sim.emitPulse(3000U, 100U);
    (void)sim.emitPulse(2999U, 100U);  // Below 3000 us -> resets streak to 0!
    (void)sim.emitPulse(3000U, 100U);
    engine.tick();
    assert(hal.isSync2wActive() && hal.sync2w_isr_hiz_calls_ == 1);

    (void)sim.emitPulse(560U, 50U);  // Enter DownlinkPwm
    assert(hal.sync2w_codec_.state() == Sync2wState::DownlinkPwm);
    // First 3000 us pulse RESYNCs DownlinkPwm -> UplinkSpi; 2nd + 3rd complete EXIT_TO_UART
    assert(sim.emitPulse(3000U, 100U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(hal.sync2w_codec_.state() == Sync2wState::UplinkSpi);
    assert(sim.emitPulse(3000U, 100U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(sim.emitPulse(3000U, 20U) == Sync2wEdgeAction::ExitToUart);
    assert(hal.sync2w_isr_hiz_calls_ == 2);
    engine.tick();
    assert(!hal.isSync2wActive());
    assert(!hal.isUartTxAttached());
  }

  // 4B: Soft commands (#SYNC2W,0*7E, QUIET, C5+QUIET) with an active QM session on kPortUart1
  // verifying cleanupUart1AfterSync2wExit() tears down active session & returns to QUIET_HIZ
  const char* soft_cmds[3] = {"#SYNC2W,0*7E\n", "QUIET\n", "C5+QUIET\n"};
  for (size_t i = 0U; i < 3U; ++i) {
    MockHal hal;
    hal.sync2w_supported_ = true;
    CompanionEngine engine(hal, hal, hal);
    engine.begin();

    feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
    assert(hal.isSync2wActive());

    Sync2wHostSim sim(hal, engine);
    sim.sendDownlinkStr("#HELLO\n");
    assert(engine.activeSessionProtocol() == ProtocolId::Quartermaster);

    sim.sendDownlinkStr(soft_cmds[i]);
    assert(!hal.isSync2wActive());
    assert(!hal.isUartTxAttached());  // Returned to QUIET_HIZ
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
    assert(engine.activeSessionProtocol() == ProtocolId::None);
  }

  // 4C: 30,000 ms frameless heartbeat watchdog (short <110us spikes & dead-band pulses do NOT
  //     refresh watchdog; valid ACK_NEXT heartbeats DO keep link alive beyond 60s)
  {
    MockHal hal;
    hal.sync2w_supported_ = true;
    CompanionEngine engine(hal, hal, hal);
    engine.begin();

    feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
    assert(hal.isSync2wActive());

    Sync2wHostSim sim(hal, engine);
    // Keep alive for 65 seconds using ONLY ACK_NEXT frame heartbeats (0 downlink commands)
    for (int sec = 0; sec < 65; ++sec) {
      sim.t_us += 1000000ULL;  // +1s
      sim.emitPulse(220U, 10U);
      engine.tick();
      assert(hal.isSync2wActive());
    }

    // Now stop sending frame heartbeats; inject short <110us & all 4 guard-band pulses
    const uint64_t last_hb_us = sim.t_us - 10ULL;
    const uint32_t non_hb_pulses[5] = {10U, 135U, 400U, 800U, 2000U};
    for (int step = 0; step < 5; ++step) {
      sim.t_us = last_hb_us + static_cast<uint64_t>(step + 1) * 5000000ULL;
      sim.emitPulse(non_hb_pulses[step], 10U);  // MUST NOT refresh watchdog
      engine.tick();
      assert(hal.isSync2wActive());
    }

    // At 29,999 ms -> still active
    sim.t_us = last_hb_us + 29999000ULL;
    sim.syncNowMs();
    engine.tick();
    assert(hal.isSync2wActive());

    // At 30,000 ms -> watchdog expires and exits to 115200 UART1 + QUIET_HIZ
    sim.t_us = last_hb_us + 30000000ULL;
    sim.syncNowMs();
    engine.tick();
    assert(!hal.isSync2wActive());
    assert(!hal.isUartTxAttached());
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  }

  printf("PASS: test_triple_exit_to_quiet_hiz\n");
}

// ---------------------------------------------------------------------------
// 5. All 5 protocols transparent passthrough over SYNC-2W v1
// ---------------------------------------------------------------------------
static void test_five_protocols_transparent_passthrough() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  const uint8_t bssid2g[6] = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x06};
  const uint8_t bssid5g[6] = {0xAA, 0xBB, 0xCC, 0x11, 0x22, 0x36};
  hal.canned_aps_.push_back(MockHal::makeAp(bssid2g, "SYNC2W_2G_AP", 6, -48));
  hal.canned_aps_.push_back(MockHal::makeAp(bssid5g, "SYNC2W_5G_AP", 36, -52));

  CompanionEngine engine(hal, hal, hal);
  engine.begin();

  // Upgrade UART1 to SYNC-2W
  feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());
  Sync2wHostSim sim(hal, engine);

  // Protocol 1: Quartermaster (#HELLO -> @H, #PLAN + #START -> @W, #STOP)
  sim.sendDownlinkStr("#HELLO\n");
  std::string qm_hello = sim.drainUplinkString();
  assert(qm_hello.find("@H,1,") != std::string::npos);
  assert(qm_hello.find(",scout-c5,") != std::string::npos);

  sim.sendDownlinkStr("#PLAN,1,US,0040,0002,30,80,110,0\n");
  std::string qm_plan = sim.drainUplinkString();
  assert(qm_plan.find(",PLAN,ok,") != std::string::npos);

  sim.sendDownlinkStr("#START\n");
  std::string qm_scan;
  for (int slice = 0; slice < 4; ++slice) {
    sim.t_us += 200000ULL;
    sim.syncNowMs();
    engine.tick();
    qm_scan += sim.drainUplinkString();
  }
  assert(qm_scan.find("@W,") != std::string::npos);
  assert(qm_scan.find("AA:BB:CC:11:22:06") != std::string::npos);
  assert(qm_scan.find("AA:BB:CC:11:22:36") != std::string::npos);
  assert(qm_scan.find("53594e4332575f32475f4150") != std::string::npos);  // hex("SYNC2W_2G_AP")
  assert(qm_scan.find("53594e4332575f35475f4150") != std::string::npos);  // hex("SYNC2W_5G_AP")

  sim.sendDownlinkStr("#STOP\n");
  (void)sim.drainUplinkString();

  // Protocol 2: Evil V2 (PING -> PONG, IDENT -> PINGEQUA|Scout Cap)
  sim.sendDownlinkStr("PING\n");
  std::string evil_pong = sim.drainUplinkString();
  assert(evil_pong.find("PONG") != std::string::npos);

  sim.sendDownlinkStr("IDENT\n");
  std::string evil_ident = sim.drainUplinkString();
  assert(evil_ident.find("PINGEQUA|") != std::string::npos);
  assert(evil_ident.find("Scout Cap") != std::string::npos);

  // Protocol 3: M5PORKCHOP (pork_caps -> exact capability banner)
  sim.sendDownlinkStr("pork_caps\n");
  std::string pork_out = sim.drainUplinkString();
  assert(pork_out.find("pork_caps|proto=1|file_get=0|gps=0|fw=c5-companion") != std::string::npos);

  // Protocol 4: Marauder-Lite (scanall + list -a -> scanned AP SSIDs, then stopscan)
  sim.sendDownlinkStr("scanall\n");
  sim.t_us += 200000ULL;
  sim.syncNowMs();
  engine.tick();
  std::string mar_out = sim.drainUplinkString();
  sim.sendDownlinkStr("list -a\n");
  mar_out += sim.drainUplinkString();
  assert(mar_out.find("SYNC2W_2G_AP") != std::string::npos ||
         mar_out.find("SYNC2W_5G_AP") != std::string::npos);
  sim.sendDownlinkStr("stopscan\n");
  (void)sim.drainUplinkString();

  // Protocol 5: C5+ (C5+IDENT -> @OK\tIDENT, C5+HELLO v2 -> C5+HELLO_ACK, C5+QUIET exits SYNC-2W)
  sim.sendDownlinkStr("C5+IDENT\n");
  std::string c5p_ident = sim.drainUplinkString();
  assert(c5p_ident.find("@OK\tIDENT\tbrand=PINGEQUA,device=scout-cap") != std::string::npos);

  sim.sendDownlinkStr("C5+HELLO\tv=2.0\n");
  std::string c5p_out = sim.drainUplinkString();
  assert(c5p_out.find("C5+HELLO_ACK\tv=2.0") != std::string::npos);

  sim.sendDownlinkStr("C5+QUIET\n");
  assert(!hal.isSync2wActive());
  assert(!hal.isUartTxAttached());

  printf("PASS: test_five_protocols_transparent_passthrough\n");
}

static uint16_t refCrc16Ccitt(const uint8_t* data, size_t len, uint16_t init = 0xFFFFU) {
  uint16_t crc = init;
  for (size_t i = 0U; i < len; ++i) {
    crc ^= static_cast<uint16_t>(static_cast<uint16_t>(data[i]) << 8U);
    for (uint8_t b = 0U; b < 8U; ++b) {
      if ((crc & 0x8000U) != 0U) {
        crc = static_cast<uint16_t>((crc << 1U) ^ 0x1021U);
      } else {
        crc = static_cast<uint16_t>(crc << 1U);
      }
    }
  }
  return crc;
}

static void test_crc16_tableless_algebra_exact_equivalence() {
  // Verify all 256 byte values against bitwise reference with init 0xFFFF
  // and verify algebraic single-step equivalence across all 256 * 65536 states.
  for (uint32_t s = 0U; s <= 0xFFFFU; ++s) {
    const uint16_t start = static_cast<uint16_t>(s);
    for (uint32_t byte_v = 0U; byte_v < 256U; ++byte_v) {
      const uint8_t b = static_cast<uint8_t>(byte_v);
      uint8_t x = static_cast<uint8_t>((start >> 8U) ^ b);
      x ^= static_cast<uint8_t>(x >> 4U);
      const uint16_t fast = static_cast<uint16_t>(
          (start << 8U) ^ (static_cast<uint16_t>(x) << 12U) ^
          (static_cast<uint16_t>(x) << 5U) ^ static_cast<uint16_t>(x));
      assert(fast == refCrc16Ccitt(&b, 1U, start));
    }
  }
  // Verify Sync2WireCodec::crc16Ccitt directly across empty, 1B..256B random streams
  assert(Sync2WireCodec::crc16Ccitt(nullptr, 10U) == 0xFFFFU);
  XorShift32 rng;
  uint8_t buf[256];
  for (size_t n = 0U; n <= sizeof(buf); ++n) {
    for (size_t i = 0U; i < n; ++i) buf[i] = static_cast<uint8_t>(rng.next() & 0xFFU);
    assert(Sync2WireCodec::crc16Ccitt(buf, n) == refCrc16Ccitt(buf, n));
  }
  printf("PASS: test_crc16_tableless_algebra_exact_equivalence\n");
}

}  // namespace

int main() {
  test_control_command_4_layer_gate();
  test_crc16_tableless_algebra_exact_equivalence();
  test_1mb_chaos_uplink_and_downlink_recovery();
  test_fast_empty_prime_guard_and_backpressure();
  test_512b_rx_full_backpressure_and_drain_recovery();
  test_512bit_all_phase_preemption_stretch_sweep();
  test_cache_disabled_concurrent_2000_edges();
  test_triple_exit_to_quiet_hiz();
  test_five_protocols_transparent_passthrough();
  printf("ALL SYNC-2W v2 HOST TESTS PASSED!\n");
  return 0;
}
