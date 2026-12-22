// SPDX-License-Identifier: MIT
// Host clean-room unit tests for SYNC-2W v4 (GPSPI2 Mode 1 + PCNT hardware half-duplex).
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
#include "protocol_bundle.h"
#include "sync2w_codec.h"

using namespace c5c;

namespace {

struct XorShift32 {
  uint32_t s = 0xC5C52026UL;
  uint32_t next() {
    uint32_t x = s;
    x ^= (x << 13U);
    x ^= (x >> 17U);
    x ^= (x << 5U);
    s = x;
    return x;
  }
};

static void feedStr(CompanionEngine& eng, PortId port, const char* s) {
  while (*s) {
    eng.feedByte(port, static_cast<uint8_t>(*s));
    ++s;
  }
}

static bool verifyNmeaLineChecksum(std::string line) {
  while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) line.pop_back();
  if (line.size() < 5U || line[0] != '@') return false;
  const size_t star = line.rfind('*');
  if (star == std::string::npos || star + 3U != line.size()) return false;
  const uint8_t want = Sync2WireCodec::computeNmeaXor(line.data() + 1U, star - 1U);
  char hex[3];
  snprintf(hex, sizeof(hex), "%02X", static_cast<unsigned>(want));
  return line[star + 1U] == hex[0] && line[star + 2U] == hex[1];
}

struct Sync2wV4HostSim {
  MockHal& hal;
  uint64_t now_us = 1000000ULL;
  uint8_t  next_dl_seq = 0U;
  uint8_t  last_tx_seq = 0U;
  bool     has_last_tx_seq = false;

  explicit Sync2wV4HostSim(MockHal& h) : hal(h) {}

  void syncNowMs() { hal.now_ms_ = static_cast<uint32_t>(now_us / 1000ULL); }

  bool runCycle(std::vector<uint8_t>* out_ul, bool has_dl, uint8_t dl_seq,
                const uint8_t* dl_data, size_t dl_len, bool is_exit,
                Sync2wUplinkMeta* out_meta, bool* out_dl_sent, bool* out_rx_full,
                bool corrupt_ul = false, bool corrupt_tok = false, bool corrupt_dl = false) {
    if (out_dl_sent) *out_dl_sent = false;
    if (out_rx_full) *out_rx_full = false;
    assert(hal.sync2w_codec_.phase() == Sync2wPhase::UplinkTx);
    assert(hal.sync2w_pcnt_target_ == kC5cSync2wUplinkClocks);
    assert(!hal.sync2w_sdio_is_input_);

    uint8_t ul_frame[kC5cSync2wFrameBytes];
    memcpy(ul_frame, hal.sync2w_hw_fifo_, sizeof(ul_frame));
    // Verify 505th clock locks BUSY=0 via Byte 63 MSB=0
    assert((ul_frame[63] & 0x80U) == 0U);
    if (corrupt_ul) ul_frame[10] ^= 0xFFU;

    now_us += 250ULL;
    const Sync2wPcntAction a1 = hal.sync2wPcntFire(nullptr, now_us);
    assert(a1 == Sync2wPcntAction::ArmRx16);
    assert(hal.sync2w_sdio_is_input_);

    Sync2wUplinkMeta meta{};
    const bool ul_ok = Sync2WireCodec::decodeUplinkFrame(ul_frame, kC5cSync2wUplinkWireBytes, &meta);
    if (out_meta) *out_meta = meta;
    if (ul_ok && meta.payload_len > 0U && out_ul) {
      if (!has_last_tx_seq || meta.tx_seq != last_tx_seq) {
        has_last_tx_seq = true;
        last_tx_seq = meta.tx_seq;
        out_ul->insert(out_ul->end(), ul_frame + 5U, ul_frame + 5U + meta.payload_len);
      }
    }

    uint8_t tok[2] = {};
    Sync2wTokenOp op = ul_ok ? Sync2wTokenOp::AckNext : Sync2wTokenOp::NackRetry;
    uint8_t seq5 = ul_ok ? static_cast<uint8_t>(meta.tx_seq & 0x1FU) : 0U;
    if (is_exit) {
      op = Sync2wTokenOp::ExitToUart;
      seq5 = kC5cSync2wExitTokenMagicSeq;
    } else if (has_dl) {
      op = ul_ok ? Sync2wTokenOp::ReqDlAck : Sync2wTokenOp::ReqDlNack;
    }
    Sync2WireCodec::encodeToken(op, seq5, tok);
    if (corrupt_tok) tok[1] ^= 0x02U;

    now_us += 20ULL;
    const Sync2wPcntAction a2 = hal.sync2wPcntFire(tok, now_us);
    if (is_exit && !corrupt_tok) {
      assert(a2 == Sync2wPcntAction::ExitToUart);
      return true;
    }
    if (!has_dl || corrupt_tok) {
      assert(a2 == Sync2wPcntAction::ArmTx505);
      return ul_ok;
    }

    assert(a2 == Sync2wPcntAction::ArmTx17);
    uint8_t grant[4];
    memcpy(grant, hal.sync2w_hw_fifo_, 4U);
    assert((grant[0] & 0xC0U) == 0x40U);
    assert(grant[1] == static_cast<uint8_t>(~grant[0]));
    assert((grant[2] & 0x80U) == 0U);
    const bool rdy = (grant[0] & 0x20U) != 0U;

    now_us += 20ULL;
    const Sync2wPcntAction a3 = hal.sync2wPcntFire(nullptr, now_us);
    if (!rdy) {
      assert(a3 == Sync2wPcntAction::ArmTx505);
      if (out_rx_full) *out_rx_full = true;
      return ul_ok;
    }
    assert(a3 == Sync2wPcntAction::ArmRx504);

    uint8_t dl_wire[kC5cSync2wDownlinkWireBytes];
    const size_t wlen = Sync2WireCodec::encodeDownlinkFrame(dl_seq, dl_data, dl_len, dl_wire, sizeof(dl_wire));
    assert(wlen == kC5cSync2wDownlinkWireBytes);
    assert((dl_wire[62] & 0x01U) == 1U);
    if (corrupt_dl) dl_wire[15] ^= 0x55U;

    now_us += 250ULL;
    const Sync2wPcntAction a4 = hal.sync2wPcntFire(dl_wire, now_us);
    assert(a4 == Sync2wPcntAction::ArmTx505);
    if (out_dl_sent) *out_dl_sent = true;
    return ul_ok;
  }

  void drainRxToEngine(CompanionEngine& eng) {
    int b;
    while ((b = hal.sync2wReadRxByte()) >= 0) {
      eng.feedByte(kPortUart1, static_cast<uint8_t>(b));
    }
  }

  bool sendDownlinkBytes(CompanionEngine& eng, const uint8_t* data, size_t len,
                         std::vector<uint8_t>* out_ul) {
    size_t off = 0U;
    while (off < len || len == 0U) {
      const size_t chunk = (len - off > kC5cSync2wMaxDlPayload) ? kC5cSync2wMaxDlPayload : (len - off);
      const uint8_t seq = next_dl_seq;
      bool ok = false;
      for (int attempt = 0; attempt < 16 && !ok; ++attempt) {
        Sync2wUplinkMeta m1{}, m2{};
        bool sent = false, rxf = false;
        runCycle(out_ul, true, seq, data + off, chunk, false, &m1, &sent, &rxf);
        if (rxf) {
          drainRxToEngine(eng);
          syncNowMs();
          eng.tick();
          continue;
        }
        assert(sent);
        runCycle(out_ul, false, 0U, nullptr, 0U, false, &m2, nullptr, nullptr);
        if (m2.crc_ok && m2.rx_ack_seq == seq && (m2.flags & kSync2wFlagDlErr) == 0U) {
          next_dl_seq = static_cast<uint8_t>(seq + 1U);
          ok = true;
        }
        drainRxToEngine(eng);
        syncNowMs();
        eng.tick();
      }
      if (!ok) return false;
      off += chunk;
      if (len == 0U) break;
    }
    return true;
  }
};

static void test_control_command_4_layer_gate() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  hal.uart_tx_attached_ = false;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();

  // Bad checksum on detached UART1 stays in QUIET_HIZ
  feedStr(eng, kPortUart1, "#SYNC2W,1*00\n");
  assert(!hal.isSync2wActive());
  assert(!hal.uart_tx_attached_);
  assert(hal.port_lines_[kPortUart1].empty());

  // USB port rejected
  feedStr(eng, kPortUsb, "#SYNC2W,1*7F\n");
  assert(!hal.isSync2wActive());
  assert(!hal.port_lines_[kPortUsb].empty());
  assert(hal.port_lines_[kPortUsb].back().find("err,port") != std::string::npos);
  assert(verifyNmeaLineChecksum(hal.port_lines_[kPortUsb].back()));

  // Valid UART1 command enters SYNC-2W v4
  feedStr(eng, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());
  assert(hal.sync2w_enter_calls_ == 1);
  assert(hal.sync2w_codec_.phase() == Sync2wPhase::UplinkTx);
  printf("  [PASS] test_control_command_4_layer_gate\n");
}

static void test_v4_codec_version_crc7_and_zero_reject() {
  uint8_t tok[2];
  Sync2WireCodec::encodeToken(Sync2wTokenOp::ReqDlAck, 0x19U, tok);
  assert((tok[1] & 0x01U) == 1U);
  Sync2wTokenOp op = Sync2wTokenOp::NackRetry;
  uint8_t seq5 = 0U;
  assert(Sync2WireCodec::decodeToken(tok, &op, &seq5));
  assert(op == Sync2wTokenOp::ReqDlAck && seq5 == 0x19U);
  tok[1] ^= 0x04U;
  assert(!Sync2WireCodec::decodeToken(tok, &op, &seq5));
  Sync2WireCodec::encodeToken(Sync2wTokenOp::AckNext, 0x05U, tok);
  tok[1] = static_cast<uint8_t>(tok[1] & 0xFEU);  // Bit 15 Pre-Tri-State cleared -> MUST reject
  assert(!Sync2WireCodec::decodeToken(tok, &op, &seq5));

  // All-zero uplink AND non-0xA5 magic with valid v4 header + CRC16 MUST be rejected
  uint8_t zeros[kC5cSync2wFrameBytes] = {};
  Sync2wUplinkMeta m{};
  assert(!Sync2WireCodec::decodeUplinkFrame(zeros, sizeof(zeros), &m));
  uint8_t bad_magic[kC5cSync2wFrameBytes] = {};
  bad_magic[0] = kC5cSync2wDownlinkMagic;  // 0x5A instead of 0xA5
  bad_magic[1] = static_cast<uint8_t>(kC5cSync2wProtoVer << 4U);
  const uint16_t bm_crc = Sync2WireCodec::crc16Ccitt(bad_magic, 61U);
  bad_magic[61] = static_cast<uint8_t>(bm_crc >> 8U);
  bad_magic[62] = static_cast<uint8_t>(bm_crc & 0xFFU);
  assert(!Sync2WireCodec::decodeUplinkFrame(bad_magic, kC5cSync2wUplinkWireBytes, &m));

  // Legacy versions 1..3 rejected
  for (uint8_t old_v = 1U; old_v <= 3U; ++old_v) {
    uint8_t frame[kC5cSync2wFrameBytes] = {};
    frame[0] = kC5cSync2wUplinkMagic;
    frame[1] = static_cast<uint8_t>(old_v << 4U);
    const uint16_t crc = Sync2WireCodec::crc16Ccitt(frame, 61U);
    frame[61] = static_cast<uint8_t>(crc >> 8U);
    frame[62] = static_cast<uint8_t>(crc & 0xFFU);
    assert(!Sync2WireCodec::decodeUplinkFrame(frame, kC5cSync2wUplinkWireBytes, &m));
  }

  // Downlink 63B layout and tail bit0=1
  uint8_t dl[kC5cSync2wDownlinkWireBytes];
  const size_t n = Sync2WireCodec::encodeDownlinkFrame(0x3AU, reinterpret_cast<const uint8_t*>("ABC"), 3U, dl, sizeof(dl));
  assert(n == 63U && dl[0] == 0x5AU && dl[1] == 0x3AU && dl[2] == 3U && (dl[62] & 0x01U) == 1U);

  // Direct codec guard checks: Byte 63 BUSY=0 lock, ExitToUart magic seq, wrong AckNext seq, and DL tail check
  Sync2WireCodec c;
  c.reset(1000ULL);
  const uint8_t msg4[4] = {'T', 'E', 'S', 'T'};
  assert(c.enqueueTxAtomic(msg4, sizeof(msg4)));
  // Flush initial empty frame with AckNext(0) so active frame becomes seq=0 with 4B payload
  uint8_t tok0[2];
  Sync2WireCodec::encodeToken(Sync2wTokenOp::AckNext, 0U, tok0);
  assert(c.onPcntThresholdIsr(nullptr, 1100ULL) == Sync2wPcntAction::ArmRx16);
  assert(c.onPcntThresholdIsr(tok0, 1200ULL) == Sync2wPcntAction::ArmTx505);
  assert(c.activeFrameHasData() && c.currentTxSeq() == 0U && c.activeTxFrame()[63] == 0x00U);

  // Wrong seq_lo5 in AckNext MUST retry instead of advancing tx_seq_
  uint8_t tok_wrong[2];
  Sync2WireCodec::encodeToken(Sync2wTokenOp::AckNext, 0x07U, tok_wrong);
  assert(c.onPcntThresholdIsr(nullptr, 1300ULL) == Sync2wPcntAction::ArmRx16);
  assert(c.onPcntThresholdIsr(tok_wrong, 1400ULL) == Sync2wPcntAction::ArmTx505);
  assert(c.currentTxSeq() == 0U && c.txFramesRetried() == 1U);

  // ExitToUart with non-0x15 seq_lo5 AND explicit NackRetry MUST NOT exit or mutate tx_seq_
  uint8_t tok_bad_exit[2];
  Sync2WireCodec::encodeToken(Sync2wTokenOp::ExitToUart, 0x01U, tok_bad_exit);
  assert(c.onPcntThresholdIsr(nullptr, 1500ULL) == Sync2wPcntAction::ArmRx16);
  assert(c.onPcntThresholdIsr(tok_bad_exit, 1600ULL) == Sync2wPcntAction::ArmTx505);
  assert(!c.isExitRequested() && c.currentTxSeq() == 0U);
  uint8_t tok_nack[2];
  Sync2WireCodec::encodeToken(Sync2wTokenOp::NackRetry, 0U, tok_nack);
  assert(c.onPcntThresholdIsr(nullptr, 1620ULL) == Sync2wPcntAction::ArmRx16);
  assert(c.onPcntThresholdIsr(tok_nack, 1640ULL) == Sync2wPcntAction::ArmTx505);
  assert(c.currentTxSeq() == 0U);

  // Corrupted downlink Byte 62 complement tail (with valid CRC16 over 0..59) MUST be rejected
  uint8_t tok_req_dl[2];
  Sync2WireCodec::encodeToken(Sync2wTokenOp::ReqDlAck, 0U, tok_req_dl);
  assert(c.onPcntThresholdIsr(nullptr, 1700ULL) == Sync2wPcntAction::ArmRx16);
  assert(c.onPcntThresholdIsr(tok_req_dl, 1800ULL) == Sync2wPcntAction::ArmTx17);
  assert(c.activeGrantFrame()[2] == 0x00U);
  assert(c.onPcntThresholdIsr(nullptr, 1900ULL) == Sync2wPcntAction::ArmRx504);
  uint8_t bad_tail_dl[kC5cSync2wDownlinkWireBytes];
  assert(Sync2WireCodec::encodeDownlinkFrame(0x11U, msg4, sizeof(msg4), bad_tail_dl, sizeof(bad_tail_dl)) == 63U);
  bad_tail_dl[62] ^= 0x02U;
  assert(c.onPcntThresholdIsr(bad_tail_dl, 2000ULL) == Sync2wPcntAction::ArmTx505);
  assert(c.dlFramesErr() == 1U && !c.hasRxAckSeq() && c.rxAvailable() == 0U);
  printf("  [PASS] test_v4_codec_version_crc7_and_zero_reject\n");
}

static void test_1mb_chaos_uplink_and_downlink_recovery() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  assert(hal.enterSync2w());
  Sync2wV4HostSim sim(hal);
  XorShift32 rng;

  constexpr size_t kTotalBytes = 1024U * 1024U;
  std::vector<uint8_t> expected_ul;
  expected_ul.reserve(kTotalBytes);
  std::vector<uint8_t> received_ul;
  received_ul.reserve(kTotalBytes);

  std::vector<uint8_t> expected_dl;
  std::vector<uint8_t> received_dl;

  size_t produced = 0U;
  uint32_t iter = 0U;
  while (received_ul.size() < kTotalBytes) {
    while (produced < kTotalBytes && hal.sync2w_codec_.txFreeSpace() >= 64U) {
      uint8_t blk[64];
      const size_t n = (kTotalBytes - produced > 64U) ? 64U : (kTotalBytes - produced);
      for (size_t i = 0U; i < n; ++i) blk[i] = static_cast<uint8_t>(rng.next() & 0xFFU);
      assert(hal.sync2w_codec_.enqueueTxAtomic(blk, n));
      expected_ul.insert(expected_ul.end(), blk, blk + n);
      produced += n;
    }

    const uint32_t r = rng.next() % 100U;
    const bool inject_ul = (r < 5U);
    const bool inject_tok = (r >= 5U && r < 10U);
    const bool do_dl = ((iter % 31U) == 0U);
    if (do_dl) {
      uint8_t dl_msg[40];
      for (size_t i = 0U; i < sizeof(dl_msg); ++i) dl_msg[i] = static_cast<uint8_t>(rng.next() & 0xFFU);
      const uint8_t seq = sim.next_dl_seq;
      bool acked = false;
      for (int a = 0; a < 10 && !acked; ++a) {
        const bool inject_dl = (a == 0 && (rng.next() % 5U) == 0U);
        Sync2wUplinkMeta m1{}, m2{};
        bool sent = false, rxf = false;
        sim.runCycle(&received_ul, true, seq, dl_msg, sizeof(dl_msg), false, &m1, &sent, &rxf, false, false, inject_dl);
        if (rxf) {
          int b;
          while ((b = hal.sync2wReadRxByte()) >= 0) received_dl.push_back(static_cast<uint8_t>(b));
          continue;
        }
        sim.runCycle(&received_ul, false, 0U, nullptr, 0U, false, &m2, nullptr, nullptr);
        if (m2.crc_ok && m2.rx_ack_seq == seq && (m2.flags & kSync2wFlagDlErr) == 0U) {
          sim.next_dl_seq = static_cast<uint8_t>(seq + 1U);
          expected_dl.insert(expected_dl.end(), dl_msg, dl_msg + sizeof(dl_msg));
          acked = true;
        }
      }
      assert(acked);
      int b;
      while ((b = hal.sync2wReadRxByte()) >= 0) received_dl.push_back(static_cast<uint8_t>(b));
    } else {
      Sync2wUplinkMeta m{};
      sim.runCycle(&received_ul, false, 0U, nullptr, 0U, false, &m, nullptr, nullptr, inject_ul, inject_tok, false);
    }
    iter++;
  }

  assert(received_ul == expected_ul);
  assert(received_dl == expected_dl);
  assert(hal.sync2w_codec_.tokenErrors() > 0U);
  assert(hal.sync2w_codec_.dlFramesErr() > 0U);
  assert(hal.sync2w_codec_.txFramesRetried() > 0U);
  printf("  [PASS] test_1mb_chaos_uplink_and_downlink_recovery (%zuB UL + %zuB DL, 0 byte diff)\n",
         received_ul.size(), received_dl.size());
}

static void test_rx_full_grant_backpressure_and_intra_frame_resync() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  assert(hal.enterSync2w());
  Sync2wV4HostSim sim(hal);

  // Fill RX ring to trigger grant rx_ready=0 backpressure
  uint8_t fill[57];
  memset(fill, 'X', sizeof(fill));
  for (int i = 0; i < 8; ++i) {
    Sync2wUplinkMeta m1{}, m2{};
    bool sent = false, rxf = false;
    sim.runCycle(nullptr, true, sim.next_dl_seq, fill, sizeof(fill), false, &m1, &sent, &rxf);
    assert(sent && !rxf);
    sim.runCycle(nullptr, false, 0U, nullptr, 0U, false, &m2, nullptr, nullptr);
    assert(m2.crc_ok && m2.rx_ack_seq == sim.next_dl_seq);
    sim.next_dl_seq++;
  }
  assert(hal.sync2w_codec_.rxFreeSpace() < kC5cSync2wMaxDlPayload);

  // Next REQ_DL MUST receive rx_ready=0 in DL_GRANT and bounce cleanly to UplinkTx (without advancing rx_ack_seq)
  const uint8_t prev_ack = hal.sync2w_codec_.lastRxAckSeq();
  Sync2wUplinkMeta m_bp{};
  bool sent_bp = true, rxf_bp = false;
  sim.runCycle(nullptr, true, sim.next_dl_seq, fill, sizeof(fill), false, &m_bp, &sent_bp, &rxf_bp);
  assert(!sent_bp && rxf_bp);
  assert(hal.sync2w_codec_.phase() == Sync2wPhase::UplinkTx);
  assert(hal.sync2w_codec_.lastRxAckSeq() == prev_ack);

  // Drain RX and verify immediate recovery
  int drained = 0;
  while (hal.sync2wReadRxByte() >= 0) drained++;
  assert(drained == 8 * 57);
  Sync2wUplinkMeta m_ok{};
  bool sent_ok = false, rxf_ok = true;
  sim.runCycle(nullptr, true, sim.next_dl_seq, fill, 10U, false, &m_ok, &sent_ok, &rxf_ok);
  assert(sent_ok && !rxf_ok);

  // Simulate mid-frame stall (stuck in TokenRx) -> intra-frame resync returns cleanly to UplinkTx
  assert(hal.sync2wPcntFire(nullptr, sim.now_us + 100ULL) == Sync2wPcntAction::ArmRx16);
  assert(hal.sync2w_codec_.phase() == Sync2wPhase::TokenRx);
  assert(hal.sync2wIntraFrameResync(sim.now_us + 300000ULL) == Sync2wPcntAction::ArmTx505);
  assert(hal.sync2w_codec_.phase() == Sync2wPhase::UplinkTx);
  assert(hal.sync2w_codec_.resyncCount() == 1U);
  printf("  [PASS] test_rx_full_grant_backpressure_and_intra_frame_resync\n");
}

static void test_exit_token_watchdog_and_five_protocols_passthrough() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();

  feedStr(eng, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());
  Sync2wV4HostSim sim(hal);

  // Pass all 5 coexisting protocols over SYNC-2W v4 and verify end-to-end responses
  std::vector<uint8_t> ul_bytes;
  const char* all_cmds = "#HELLO\nC5+HELLO\nPING\npork_caps\nstopscan\n";
  assert(sim.sendDownlinkBytes(eng, reinterpret_cast<const uint8_t*>(all_cmds), strlen(all_cmds), &ul_bytes));
  for (int i = 0; i < 16; ++i) {
    Sync2wUplinkMeta m{};
    sim.runCycle(&ul_bytes, false, 0U, nullptr, 0U, false, &m, nullptr, nullptr);
  }
  std::string out(ul_bytes.begin(), ul_bytes.end());
  assert(out.find("@H,") != std::string::npos);
  assert(out.find("@OK\tC5P\t1.0") != std::string::npos);
  assert(out.find("PONG") != std::string::npos);
  assert(out.find("pork_caps|proto=1") != std::string::npos);
  assert(out.find("Stopping") != std::string::npos || out.find("stop") != std::string::npos ||
         out.find("Scan") != std::string::npos);

  // Clean EXIT_TO_UART token
  Sync2wUplinkMeta m_ex{};
  assert(sim.runCycle(&ul_bytes, false, 0U, nullptr, 0U, true, &m_ex, nullptr, nullptr));
  assert(hal.sync2w_codec_.isExitRequested());
  assert(hal.sync2w_isr_hiz_calls_ == 1);
  assert(hal.pollSync2w(hal.now_ms_));
  assert(!hal.isSync2wActive());

  // Re-enter and verify 30s watchdog auto-exit
  feedStr(eng, kPortUart1, "#SYNC2W,1*7F\n");
  assert(hal.isSync2wActive());
  assert(!hal.sync2w_codec_.checkWatchdogExpired(hal.sync2w_now_us_ + 29000000ULL));
  assert(hal.sync2w_codec_.checkWatchdogExpired(hal.sync2w_now_us_ + 31000000ULL));
  printf("  [PASS] test_exit_token_watchdog_and_five_protocols_passthrough\n");
}

static void test_concurrent_cache_off_pcnt_isr_stress() {
  MockHal hal;
  hal.sync2w_supported_ = true;
  assert(hal.enterSync2w());

  std::atomic<bool> stop{false};
  std::thread t_isr([&]() {
    uint64_t ts = 2000000ULL;
    uint8_t tok[2];
    Sync2WireCodec::encodeToken(Sync2wTokenOp::AckNext, 0U, tok);
    for (int i = 0; i < 1500 && !stop.load(); ++i) {
      ts += 200ULL;
      (void)hal.sync2wPcntFire(nullptr, ts);
      ts += 20ULL;
      (void)hal.sync2wPcntFire(tok, ts);
    }
  });
  hal.sync2w_cache_disabled_.store(true, std::memory_order_release);
  for (int i = 0; i < 500; ++i) {
    const uint8_t msg[8] = {'S', 'Y', 'N', 'C', '2', 'W', '4', '\n'};
    (void)hal.writeRawBytes(kPortUart1, msg, sizeof(msg));
  }
  t_isr.join();
  hal.sync2w_cache_disabled_.store(false, std::memory_order_release);
  assert(hal.sync2w_cache_off_edges_.load() > 0U);
  hal.exitSync2w();
  printf("  [PASS] test_concurrent_cache_off_pcnt_isr_stress (%u cache-off ISR fires)\n",
         hal.sync2w_cache_off_edges_.load());
}

}  // namespace

int main() {
  printf("=== test_sync2w (SYNC-2W v4) ===\n");
  test_control_command_4_layer_gate();
  test_v4_codec_version_crc7_and_zero_reject();
  test_1mb_chaos_uplink_and_downlink_recovery();
  test_rx_full_grant_backpressure_and_intra_frame_resync();
  test_exit_token_watchdog_and_five_protocols_passthrough();
  test_concurrent_cache_off_pcnt_isr_stress();
  printf("ALL SYNC-2W v4 HOST TESTS PASSED.\n");
  return 0;
}
