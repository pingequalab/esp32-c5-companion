// SPDX-License-Identifier: MIT
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <string>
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

// Host-side SYNC-2W pulse & wire simulator driving MockHal::sync2wClockEdge()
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
    hal.sync2w_now_us_ = t_us;
  }

  void emitPulse(uint32_t high_us, uint32_t low_gap_us = 12U) {
    hal.sync2wClockEdge(true, t_us);
    t_us += high_us;
    hal.sync2wClockEdge(false, t_us);
    t_us += low_gap_us;
    syncNowMs();
  }

  void clockUplinkBits(size_t bits, uint32_t half_us = 4U) {
    for (size_t i = 0U; i < bits; ++i) {
      hal.sync2wClockEdge(true, t_us);
      t_us += half_us;
      hal.sync2wClockEdge(false, t_us);
      t_us += half_us;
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
    emitPulse(560U, 20U);
    assert(hal.sync2w_codec_.state() == Sync2wState::DownlinkPwm);

    if (inject_preempt_restart) {
      // Send a partial prefix + one OS-preempted distorted pulse (95 us), then RESTART_DOWNLINK
      const size_t partial_bytes = (flen > 2U) ? 2U : 1U;
      for (size_t i = 0U; i < partial_bytes; ++i) {
        for (int b = 7; b >= 0; --b) {
          emitPulse(((frame[i] >> b) & 1U) ? 38U : 8U, 10U);
        }
      }
      emitPulse(95U, 15U);   // Distorted pulse inside dead band (66..159 us)
      emitPulse(560U, 20U);  // RESTART_DOWNLINK clears partial & malformed flag
      assert(hal.sync2w_codec_.state() == Sync2wState::DownlinkPwm);
    }

    for (size_t i = 0U; i < flen; ++i) {
      for (int b = 7; b >= 0; --b) {
        emitPulse(((frame[i] >> b) & 1U) ? 38U : 8U, 10U);
      }
    }
    // COMMIT (220 us)
    emitPulse(220U, 20U);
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

  // Pulls all currently queued uplink bytes via 64B frames + ACK_NEXT
  std::string drainUplinkString(size_t max_frames = 128U) {
    std::string out;
    for (size_t i = 0U; i < max_frames; ++i) {
      // Allow >=50us bus quiet gap so idle empty frame primes if TX ring just received bytes
      t_us += 60U;
      syncNowMs();
      engine.tick();
      uint8_t wire[kC5cSync2wFrameBytes];
      memcpy(wire, hal.sync2w_codec_.activeTxFrame(), sizeof(wire));
      Sync2wUplinkMeta meta{};
      const bool ok = Sync2WireCodec::decodeUplinkFrame(wire, &meta);
      assert(ok);
      if (meta.is_empty_fast) {
        clockUplinkBits(8U);
        break;
      }
      clockUplinkBits(512U);
      if (meta.payload_len > 0U) {
        out.append(reinterpret_cast<const char*>(wire + 5U), meta.payload_len);
      }
      emitPulse(220U, 15U);  // ACK_NEXT
      if ((meta.flags & kSync2wFlagMoreTx) == 0U && hal.sync2w_codec_.activeFrameIsEmpty()) {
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

  printf("PASS: test_control_command_4_layer_gate\n");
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

    // Opportunistically prime from idle empty frame after 60 us quiet gap
    t_us += 60U;
    (void)codec.tryPrimeIdleTxFrame(t_us);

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
      // Falling edge after tainted burst -> MUST return None (neither ACK_NEXT nor EXIT_TO_UART!)
      assert(codec.onClockEdgeIsr(false, t_us) == Sync2wEdgeAction::None);
      assert(codec.state() == Sync2wState::UplinkSpi);
      t_us += 15U;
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
      assert(emitPulse(560U, 15U) == Sync2wEdgeAction::EnterDownlink);
      if (do_preempt) {
        for (size_t i = 0U; i < 3U && i < dl_flen; ++i) {
          for (int b = 7; b >= 0; --b) {
            assert(emitPulse(((dl_wire[i] >> b) & 1U) ? 38U : 8U, 8U) == Sync2wEdgeAction::None);
          }
        }
        // OS preempted pulse (90 us) inside dead band -> taints frame
        assert(emitPulse(90U, 10U) == Sync2wEdgeAction::None);
        // Host detects preemption via perf_counter_ns & sends RESTART_DOWNLINK (560 us)
        assert(emitPulse(560U, 15U) == Sync2wEdgeAction::None);
        injected_dl_restarts++;
      }

      for (size_t i = 0U; i < dl_flen; ++i) {
        for (int b = 7; b >= 0; --b) {
          assert(emitPulse(((dl_wire[i] >> b) & 1U) ? 38U : 8U, 8U) == Sync2wEdgeAction::None);
        }
      }
      assert(emitPulse(220U, 15U) == Sync2wEdgeAction::ReloadTxFrame);
      assert(codec.hasRxAckSeq() && codec.lastRxAckSeq() == this_seq);

      expected_rx.insert(expected_rx.end(), dl_payload, dl_payload + dl_len);
      int rb = -1;
      while ((rb = codec.dequeueRxByte()) >= 0) {
        received_rx.push_back(static_cast<uint8_t>(rb));
      }

      // Occasionally simulate missed uplink ACK by resending exact same dl_seq -> must dedup!
      if ((frame_iters % 332U) == 0U) {
        assert(emitPulse(560U, 15U) == Sync2wEdgeAction::EnterDownlink);
        for (size_t i = 0U; i < dl_flen; ++i) {
          for (int b = 7; b >= 0; --b) {
            assert(emitPulse(((dl_wire[i] >> b) & 1U) ? 38U : 8U, 8U) == Sync2wEdgeAction::None);
          }
        }
        assert(emitPulse(220U, 15U) == Sync2wEdgeAction::ReloadTxFrame);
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
      assert(emitPulse(1150U, 15U) == Sync2wEdgeAction::ReloadTxFrame);
      assert(codec.currentTxSeq() == expected_tx_seq);
      frame_iters++;
      continue;
    }

    if (!meta.is_empty_fast && meta.payload_len > 0U) {
      assert(meta.tx_seq == expected_tx_seq);
      received_tx.insert(received_tx.end(), wire + 5U, wire + 5U + meta.payload_len);
      expected_tx_seq = static_cast<uint8_t>(expected_tx_seq + 1U);
    }

    // Host sends ACK_NEXT (220 us)
    assert(emitPulse(220U, 15U) == Sync2wEdgeAction::ReloadTxFrame);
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
// 3. Fast empty 0x00 shortcut, 50us idle prime guard, TX/RX atomic backpressure & DL CRC error
// ---------------------------------------------------------------------------
static void test_fast_empty_prime_guard_and_backpressure() {
  Sync2WireCodec codec;
  uint64_t t_us = 500000ULL;
  codec.reset(t_us);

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

  // Enqueue 10 bytes, verify tryPrimeIdleTxFrame respects 50us quiet gap
  const uint8_t msg[10] = {'H', 'E', 'L', 'L', 'O', '_', 'S', '2', 'W', '\n'};
  assert(codec.enqueueTxAtomic(msg, sizeof(msg)));
  // Simulate a recent SPI clock falling edge 20us ago -> prime must refuse to avoid shift tear
  codec.onClockEdgeIsr(true, t_us);
  t_us += 5U;
  codec.onClockEdgeIsr(false, t_us);
  assert(!codec.tryPrimeIdleTxFrame(t_us + 20U));
  assert(codec.activeFrameIsEmpty());

  // After >=50us bus quiet gap, idle prime succeeds and loads 0xA5 frame
  t_us += 55U;
  assert(codec.tryPrimeIdleTxFrame(t_us));
  assert(!codec.activeFrameIsEmpty());
  assert(!codec.activeFrameWasClocked());
  Sync2wUplinkMeta meta{};
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert(!meta.is_empty_fast && meta.payload_len == 10U);
  assert(memcmp(codec.activeTxFrame() + 5U, msg, 10U) == 0);

  auto emitPulse = [&](uint32_t high_us) -> Sync2wEdgeAction {
    (void)codec.onClockEdgeIsr(true, t_us);
    t_us += high_us;
    const Sync2wEdgeAction act = codec.onClockEdgeIsr(false, t_us);
    t_us += 10U;
    return act;
  };

  // Race regression (Reviewer-A BLOCK #1): if a delayed ACK_NEXT from the previous empty 0x00
  // frame arrives BEFORE the host clocks a single bit of this freshly-primed 0xA5 frame, C5
  // MUST retain the 10-byte payload & keep tx_seq==0 (zero silent data loss!).
  assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
  assert(codec.currentTxSeq() == 0U);
  assert(codec.txFramesAcked() == 0U);
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert(!meta.is_empty_fast && meta.payload_len == 10U);
  assert(memcmp(codec.activeTxFrame() + 5U, msg, 10U) == 0);

  // Downlink malformed boundary checks (oversize >=70B, short <5B, unaligned bits, bad magic
  // with valid CRC16, and dead-band 90us pulse followed directly by COMMIT without RESTART)
  auto sendRawDlBits = [&](const uint8_t* bytes, size_t nbytes, size_t extra_zero_bits = 0U) {
    assert(emitPulse(560U) == Sync2wEdgeAction::EnterDownlink);
    for (size_t i = 0U; i < nbytes; ++i) {
      for (int b = 7; b >= 0; --b) {
        assert(emitPulse(((bytes[i] >> b) & 1U) ? 38U : 8U) == Sync2wEdgeAction::None);
      }
    }
    for (size_t e = 0U; e < extra_zero_bits; ++e) {
      assert(emitPulse(8U) == Sync2wEdgeAction::None);
    }
    assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
  };

  uint32_t expected_dl_errs = 0U;
  // (a) Oversized 100-byte downlink frame (>69B max, 0xAA has LSB=0 -> hits bit-0 write path with non-zero bytes)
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

  // (e) Dead-band 90us distorted pulse followed directly by COMMIT (NO RESTART_DOWNLINK) -> rejected
  assert(emitPulse(560U) == Sync2wEdgeAction::EnterDownlink);
  for (size_t i = 0U; i < valid_0b_len; ++i) {
    for (int b = 7; b >= 0; --b) {
      assert(emitPulse(((valid_0b[i] >> b) & 1U) ? 38U : 8U) == Sync2wEdgeAction::None);
    }
  }
  assert(emitPulse(90U) == Sync2wEdgeAction::None);   // Dead-band pulse taints dl_malformed_
  assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
  expected_dl_errs++;
  assert(codec.dlFramesErr() == expected_dl_errs && !codec.hasRxAckSeq());

  // (f) Downlink bad CRC must set FLAG_DL_ERR without updating rx_ack_seq or writing RX ring
  uint8_t dl_bad[kC5cSync2wMaxDlFrameBytes];
  const uint8_t p[4] = {'T', 'E', 'S', 'T'};
  const size_t flen = Sync2WireCodec::encodeDownlinkFrame(7U, p, 4U, dl_bad, sizeof(dl_bad));
  dl_bad[flen - 1U] ^= 0xFFU;  // Corrupt CRC
  sendRawDlBits(dl_bad, flen);
  expected_dl_errs++;
  assert(codec.rxAvailable() == 0U);
  assert(!codec.hasRxAckSeq());
  assert(codec.dlFramesErr() == expected_dl_errs);
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert((meta.flags & kSync2wFlagDlErr) != 0U);
  // Original un-ACKed TX data frame must still be intact (piggybacked error flag)
  assert(meta.payload_len == 10U);
  assert(memcmp(codec.activeTxFrame() + 5U, msg, 10U) == 0);

  // RX ring full backpressure: fill RX ring to 512B (8 x 64B), then 9th 64B frame must NOT advance rx_ack_seq
  uint8_t blk[64];
  memset(blk, 0x42, sizeof(blk));
  for (uint8_t seq = 10U; seq < 18U; ++seq) {
    uint8_t f[kC5cSync2wMaxDlFrameBytes];
    const size_t n = Sync2WireCodec::encodeDownlinkFrame(seq, blk, 64U, f, sizeof(f));
    assert(emitPulse(560U) == Sync2wEdgeAction::EnterDownlink);
    for (size_t i = 0U; i < n; ++i) {
      for (int b = 7; b >= 0; --b) {
        (void)emitPulse(((f[i] >> b) & 1U) ? 38U : 8U);
      }
    }
    assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
    assert(codec.lastRxAckSeq() == seq);
  }
  assert(codec.rxAvailable() == kC5cSync2wRxRingCap);
  assert(codec.rxFreeSpace() == 0U);
  assert(Sync2WireCodec::decodeUplinkFrame(codec.activeTxFrame(), &meta));
  assert((meta.flags & kSync2wFlagRxFull) != 0U);

  // 9th frame (seq=18) must be rejected atomically by RX backpressure
  uint8_t f9[kC5cSync2wMaxDlFrameBytes];
  const size_t n9 = Sync2WireCodec::encodeDownlinkFrame(18U, blk, 16U, f9, sizeof(f9));
  assert(emitPulse(560U) == Sync2wEdgeAction::EnterDownlink);
  for (size_t i = 0U; i < n9; ++i) {
    for (int b = 7; b >= 0; --b) {
      (void)emitPulse(((f9[i] >> b) & 1U) ? 38U : 8U);
    }
  }
  assert(emitPulse(220U) == Sync2wEdgeAction::ReloadTxFrame);
  assert(codec.lastRxAckSeq() == 17U);  // Did NOT advance to 18!
  assert(codec.rxAvailable() == kC5cSync2wRxRingCap);

  printf("PASS: test_fast_empty_prime_guard_and_backpressure\n");
}

// ---------------------------------------------------------------------------
// 4. Triple exit back to 115200 UART1 + QUIET_HIZ (pulse, soft cmd, 30s watchdog)
// ---------------------------------------------------------------------------
static void test_triple_exit_to_quiet_hiz() {
  // 4A: EXIT_TO_UART (>=3000 us) pulse from UplinkSpi & from DownlinkPwm
  {
    MockHal hal;
    hal.sync2w_supported_ = true;
    CompanionEngine engine(hal, hal, hal);
    engine.begin();

    feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
    assert(hal.isSync2wActive());

    Sync2wHostSim sim(hal, engine);
    // Start a QM session on kPortUart1 so we verify exit cleans up active session too
    sim.sendDownlinkStr("#HELLO\n");
    assert(engine.activeSessionProtocol() == ProtocolId::Quartermaster);

    // 4500 us EXIT_TO_UART pulse -> immediate ISR Hi-Z + tick() tears down SYNC-2W & session
    sim.emitPulse(4500U, 20U);
    assert(hal.sync2w_isr_hiz_calls_ == 1);
    assert(hal.sync2w_codec_.isExitRequested());
    engine.tick();
    assert(!hal.isSync2wActive());
    assert(!hal.isUartTxAttached());  // Returned to QUIET_HIZ
    assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
    assert(engine.activeSessionProtocol() == ProtocolId::None);

    // Re-enter SYNC-2W, verify 2999 us does NOT exit, enter DownlinkPwm mid-frame, then 3000 us exits
    feedStr(engine, kPortUart1, "#SYNC2W,1*7F\n");
    assert(hal.isSync2wActive());
    sim.t_us = static_cast<uint64_t>(hal.now_ms_) * 1000ULL + 1000ULL;
    sim.emitPulse(2999U, 20U);  // Just below 3000 us threshold -> stays active
    engine.tick();
    assert(hal.isSync2wActive());
    assert(hal.sync2w_isr_hiz_calls_ == 1);

    sim.emitPulse(560U, 15U);  // Enter DownlinkPwm
    assert(hal.sync2w_codec_.state() == Sync2wState::DownlinkPwm);
    sim.emitPulse(3000U, 20U);  // Exact 3000 us threshold -> ExitToUart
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
  test_triple_exit_to_quiet_hiz();
  test_five_protocols_transparent_passthrough();
  printf("ALL SYNC-2W v1 HOST TESTS PASSED!\n");
  return 0;
}
