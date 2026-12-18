#include <assert.h>
#include <stdio.h>
#include <string.h>

#include <string>
#include <vector>

#include "c5p_v2_codec.h"
#include "companion_engine.h"
#include "mock_hal.h"
#include "wifi_mgmt_parser.h"

namespace {

using namespace c5c;
using namespace c5c::c5pv2;

void sendStr(CompanionEngine& eng, PortId port, const char* s) {
  eng.feedBytes(port, reinterpret_cast<const uint8_t*>(s), strlen(s));
}

void sendV2(CompanionEngine& eng,
            PortId port,
            MsgType type,
            uint8_t seq,
            const uint8_t* payload = nullptr,
            size_t payload_len = 0U,
            uint8_t flags = 0U) {
  uint8_t wire[kMaxWireBytes];
  const size_t wlen = encodeWireFrame(type, flags, seq, payload, payload_len, wire, sizeof(wire));
  assert(wlen > 0U && wlen <= kMaxWireBytes);
  eng.feedBytes(port, wire, wlen);
}

std::vector<DecodedFrame> decodeAllWireFrames(const std::vector<uint8_t>& raw) {
  std::vector<DecodedFrame> out;
  size_t start = 0U;
  for (size_t i = 0; i < raw.size(); ++i) {
    if (raw[i] == 0x00U) {
      if (i > start) {
        DecodedFrame f;
        const bool ok = decodeCobsBody(raw.data() + start, i - start, &f);
        assert(ok);
        out.push_back(f);
      }
      start = i + 1U;
    }
  }
  return out;
}

std::vector<uint8_t> makeBeaconFrame(const uint8_t bssid[6], const char* ssid, uint8_t ds_ch) {
  std::vector<uint8_t> f(36U, 0U);
  f[0] = 0x80U;  // Beacon
  f[1] = 0x00U;
  memset(f.data() + 4U, 0xFF, 6U);
  memcpy(f.data() + 10U, bssid, 6U);
  memcpy(f.data() + 16U, bssid, 6U);
  const size_t slen = strlen(ssid);
  f.push_back(0U);
  f.push_back(static_cast<uint8_t>(slen));
  f.insert(f.end(), ssid, ssid + slen);
  f.push_back(3U);
  f.push_back(1U);
  f.push_back(ds_ch);
  return f;
}

std::vector<uint8_t> makeProbeReqFrame(const uint8_t sta[6], const char* ssid) {
  std::vector<uint8_t> f(24U, 0U);
  f[0] = 0x40U;  // ProbeReq
  f[1] = 0x00U;
  memset(f.data() + 4U, 0xFF, 6U);
  memcpy(f.data() + 10U, sta, 6U);
  memset(f.data() + 16U, 0xFF, 6U);
  const size_t slen = strlen(ssid);
  f.push_back(0U);
  f.push_back(static_cast<uint8_t>(slen));
  f.insert(f.end(), ssid, ssid + slen);
  return f;
}

std::vector<uint8_t> makeQosEapolFrame(size_t eapol_body_len, bool protected_bit = false) {
  // 24B base + 2B QoS + 8B LLC/SNAP (0x888E) + eapol_body_len
  std::vector<uint8_t> f(26U, 0U);
  f[0] = 0x88U;  // QoS Data (Type=2, Subtype=8)
  f[1] = protected_bit ? 0x42U : 0x02U;  // FromDS (+ optional Protected)
  const uint8_t llc[8] = {0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00, 0x88, 0x8E};
  f.insert(f.end(), llc, llc + 8U);
  for (size_t i = 0; i < eapol_body_len; ++i) {
    f.push_back(static_cast<uint8_t>((i + 1U) & 0xFFU));
  }
  return f;
}

std::vector<uint8_t> makeDeauthFrame() {
  std::vector<uint8_t> f(26U, 0U);
  f[0] = 0xC0U;  // Management Deauth
  f[1] = 0x00U;
  f[24] = 0x07U;  // Reason code 7
  return f;
}

void enterActiveV2Uart(MockHal& hal, CompanionEngine& eng, uint32_t baud = 921600U, uint16_t tok = 0xA55AU) {
  sendStr(eng, kPortUart1, "C5+HELLO\tv=2.0\thost=adv\tmax_baud=921600\n");
  assert(eng.activeSessionProtocol() == ProtocolId::C5Plus);
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Negotiated);
  assert(!hal.uart_lines_.empty());
  assert(hal.uart_lines_.back().find("C5+HELLO_ACK\tv=2.0\t") == 0U);
#if C5C_ENABLE_RESEARCH_TX
  assert(hal.uart_lines_.back().find("TX_NON_DFS") != std::string::npos);
#else
  assert(hal.uart_lines_.back().find("TX_NON_DFS") == std::string::npos);
#endif

  hal.clearOutputs();
  char cmd[64];
  snprintf(cmd, sizeof(cmd), "C5+BAUD\t%lu\t0x%04X\n",
           static_cast<unsigned long>(baud), static_cast<unsigned>(tok));
  sendStr(eng, kPortUart1, cmd);
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0].find("C5+BAUD_ACK\t") == 0U);
  assert(hal.portBaudRate(kPortUart1) == baud);
  assert(eng.isPortInRawStream(kPortUart1));
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::BaudVerify);

  hal.clearOutputs();
  uint8_t pl[2];
  writeLe16(pl, tok);
  sendV2(eng, kPortUart1, MsgType::Ping, 1U, pl, sizeof(pl));
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Active);
  auto frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U);
  assert(frames[0].type == MsgType::Pong);
  assert(frames[0].payload_len == 2U);
  assert(readLe16(frames[0].payload) == tok);
  hal.clearOutputs();
}

void test_cobs_and_crc16_roundtrip_and_malformed() {
  // Standard CRC-16/CCITT-FALSE check value for "123456789" == 0x29B1
  const uint8_t vec[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  assert(crc16Ccitt(vec, sizeof(vec)) == 0x29B1U);

  // Roundtrip edge payloads: empty, all-zero, non-zero, max 246B
  const size_t lens[] = {0U, 1U, 16U, 120U, kMaxPayloadBytes};
  for (size_t len : lens) {
    uint8_t pl[kMaxPayloadBytes];
    for (size_t i = 0; i < len; ++i) {
      pl[i] = (len == 16U) ? 0x00U : static_cast<uint8_t>((i * 37U) & 0xFFU);
    }
    uint8_t wire[kMaxWireBytes];
    const size_t wlen = encodeWireFrame(MsgType::SpecHist, 0x03U, 0x42U, pl, len, wire, sizeof(wire));
    assert(wlen >= 8U && wlen <= kMaxWireBytes);
    assert(wire[wlen - 1U] == 0x00U);
    for (size_t i = 0; i + 1U < wlen; ++i) {
      assert(wire[i] != 0x00U);  // Zero-free COBS body
    }

    DecodedFrame dec;
    assert(decodeCobsBody(wire, wlen - 1U, &dec));
    assert(dec.type == MsgType::SpecHist);
    assert(dec.flags == 0x03U);
    assert(dec.seq == 0x42U);
    assert(dec.payload_len == len);
    if (len > 0U) {
      assert(memcmp(dec.payload, pl, len) == 0);
    }

    // Single-bit flip must fail CRC-16
    wire[2] ^= 0x01U;
    assert(!decodeCobsBody(wire, wlen - 1U, &dec));
  }

  // Exact 254-byte all-non-zero COBS edge case (must encode to 255B cleanly with out_cap==255)
  uint8_t raw254[254];
  for (size_t i = 0; i < sizeof(raw254); ++i) {
    raw254[i] = static_cast<uint8_t>((i % 250U) + 1U);
  }
  uint8_t enc255[255];
  const size_t elen = cobsEncode(raw254, sizeof(raw254), enc255, sizeof(enc255));
  assert(elen == 255U);
  uint8_t dec254[254];
  const size_t dlen = cobsDecode(enc255, elen, dec254, sizeof(dec254));
  assert(dlen == 254U && memcmp(dec254, raw254, 254U) == 0);

  // Max 246B all-non-zero wire frame (must stay strictly <= 254B with 0x00 delimiter)
  uint8_t nz246[kMaxPayloadBytes];
  memset(nz246, 0x5AU, sizeof(nz246));
  uint8_t wire254[kMaxWireBytes];
  const size_t w254 = encodeWireFrame(MsgType::ApNew, 0x01U, 0x7FU, nz246, sizeof(nz246), wire254, sizeof(wire254));
  assert(w254 == kMaxWireBytes);
  assert(wire254[w254 - 1U] == 0x00U);
  DecodedFrame dec246;
  assert(decodeCobsBody(wire254, w254 - 1U, &dec246));
  assert(dec246.payload_len == kMaxPayloadBytes && memcmp(dec246.payload, nz246, kMaxPayloadBytes) == 0);

  // Oversized payload >246B rejected
  uint8_t dummy[250] = {0};
  uint8_t wire[kMaxWireBytes];
  assert(encodeWireFrame(MsgType::ApNew, 0U, 0U, dummy, 247U, wire, sizeof(wire)) == 0U);

  // Malformed COBS (embedded zero / truncated block) rejected
  const uint8_t bad_zero[4] = {0x02, 0x00, 0x01, 0x01};
  const uint8_t bad_trunc[3] = {0x05, 0x11, 0x22};
  DecodedFrame dec;
  assert(!decodeCobsBody(bad_zero, sizeof(bad_zero), &dec));
  assert(!decodeCobsBody(bad_trunc, sizeof(bad_trunc), &dec));
  printf("  [PASS] test_cobs_and_crc16_roundtrip_and_malformed\n");
}

void test_v1_compat_and_v2_2pc_stepdown() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();

  // Bare C5+HELLO stays strictly v1.0 without holding active_session_
  sendStr(eng, kPortUart1, "C5+HELLO\n");
  assert(eng.activeSessionProtocol() == ProtocolId::None);
  assert(hal.uart_lines_.size() == 1U);
  assert(hal.uart_lines_[0] == "@OK\tC5P\t1.0\tESP32-C5\t2G,5G\n");

  // Detach UART1 TX and verify unknown C5+ command stays silent (and registry rejects trailing space)
  sendStr(eng, kPortUart1, "C5+QUIET\n");
  assert(!hal.isUartTxAttached());
  hal.clearOutputs();
  assert(eng.registry().findMatch("C5+HELLO ", 9U, ProtocolId::None, kPortUart1, 0UL) == nullptr);
  sendStr(eng, kPortUart1, "C5+UNKNOWN\n");
  assert(!hal.isUartTxAttached());
  assert(hal.uart_lines_.empty());

  // UART1 baud=0 MUST be rejected with @ERR\tINVALID_ARG
  hal.clearOutputs();
  sendStr(eng, kPortUart1, "C5+HELLO\tv=2.0\thost=adv\tmax_baud=921600\n");
  hal.clearOutputs();
  sendStr(eng, kPortUart1, "C5+BAUD\t0\t0x1234\n");
  assert(hal.uart_lines_.size() == 1U && hal.uart_lines_[0] == "@ERR\tINVALID_ARG\n");
  assert(!eng.isPortInRawStream(kPortUart1));

  // 2PC upgrade to 921600 -> wrong Ping token must be ignored -> timeout step-down to 115200
  sendStr(eng, kPortUart1, "C5+BAUD\t921600\t0xA55A\n");
  assert(hal.portBaudRate(kPortUart1) == 921600U);
  assert(eng.isPortInRawStream(kPortUart1));
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::BaudVerify);

  uint8_t wrong_tok[2];
  writeLe16(wrong_tok, 0x5AA5U);
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::Ping, 1U, wrong_tok, 2U);
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::BaudVerify);
  assert(hal.raw_bytes_[kPortUart1].empty());

  // Advance >=250ms without valid matching MSG_PING -> fallback to 115200 ASCII Negotiated
  hal.now_ms_ += kC5pV2BaudVerifyTimeoutMs + 5U;
  eng.tick();
  assert(!eng.isPortInRawStream(kPortUart1));
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Negotiated);

  // Host retries step-down baud 460800 and succeeds with MSG_PING -> MSG_PONG
  hal.clearOutputs();
  sendStr(eng, kPortUart1, "C5+BAUD\t460800\t0xBEEF\n");
  assert(hal.portBaudRate(kPortUart1) == 460800U);
  uint8_t pl[2];
  writeLe16(pl, 0xBEEFU);
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::Ping, 2U, pl, 2U);
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Active);
  auto frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Pong && readLe16(frames[0].payload) == 0xBEEFU);

  // >253B COBS overflow stream must discard cleanly and O(1) resync at next 0x00 delimiter
  hal.clearOutputs();
  for (size_t i = 0; i < kMaxCobsBodyBytes + 20U; ++i) {
    eng.feedByte(kPortUart1, 0x55U);
  }
  eng.feedByte(kPortUart1, 0x00U);
  assert(hal.raw_bytes_[kPortUart1].empty());
  sendV2(eng, kPortUart1, MsgType::Ping, 3U, pl, 2U);
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Pong && readLe16(frames[0].payload) == 0xBEEFU);
  printf("  [PASS] test_v1_compat_and_v2_2pc_stepdown\n");
}

void test_k3_interleaving_106ms_dfs_and_passive_only() {
  const CountryRule* us = findCountryRule("US");
  assert(us != nullptr);

  const ChannelBitmap b0 = RadioCore::buildInterleavedBitmap(0U, BandMode::All, *us);
  const ChannelBitmap b1 = RadioCore::buildInterleavedBitmap(1U, BandMode::All, *us);
  const ChannelBitmap b2 = RadioCore::buildInterleavedBitmap(2U, BandMode::All, *us);

  // Every bank must keep BIT(0) == 0 and contain all 12 hot channels (1,6,11 + 36..48,149..165)
  const uint16_t hot2g = static_cast<uint16_t>((1U << 1) | (1U << 6) | (1U << 11));
  const uint32_t hot5g = channel5gMaskForChannel(36) | channel5gMaskForChannel(40) |
                         channel5gMaskForChannel(44) | channel5gMaskForChannel(48) |
                         channel5gMaskForChannel(149) | channel5gMaskForChannel(153) |
                         channel5gMaskForChannel(157) | channel5gMaskForChannel(161) |
                         channel5gMaskForChannel(165);
  for (const ChannelBitmap& b : {b0, b1, b2}) {
    assert((b.ghz_2_channels & 0x0001U) == 0U);
    assert((b.ghz_5_channels & 0x00000001UL) == 0UL);
    assert((b.ghz_2_channels & hot2g) == hot2g);
    assert((b.ghz_5_channels & hot5g) == hot5g);
  }

  // TDWR weather radar channels 120, 124, 128 must live exclusively in Bank C (b2)
  const uint32_t tdwr = channel5gMaskForChannel(120) |
                        channel5gMaskForChannel(124) |
                        channel5gMaskForChannel(128);
  assert((b0.ghz_5_channels & tdwr) == 0UL);
  assert((b1.ghz_5_channels & tdwr) == 0UL);
  assert((b2.ghz_5_channels & tdwr) == tdwr);

  // Union of all 3 banks must exactly cover US 2.4G + US 5G
  const ChannelBitmap full_us = RadioCore::bitmapForBand(BandMode::All, *us);
  assert((b0.ghz_2_channels | b1.ghz_2_channels | b2.ghz_2_channels) == full_us.ghz_2_channels);
  assert((b0.ghz_5_channels | b1.ghz_5_channels | b2.ghz_5_channels) == full_us.ghz_5_channels);

  // Drive FAST_K3 and PASSIVE_ONLY via CompanionEngine
  MockHal hal;
  const uint8_t seed_mac[6] = {0xAA, 0x11, 0x22, 0x33, 0x44, 0x55};
  hal.canned_aps_.push_back(MockHal::makeAp(seed_mac, "Seed5G", 36, -60));
  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  enterActiveV2Uart(hal, eng);

  const uint8_t cfg_k3[4] = {
      static_cast<uint8_t>(ScanCfgMode::FastK3),
      static_cast<uint8_t>(kBandMask2G | kBandMask5G),
      0U,
      kScanCfgEmitSpecHist,
  };
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 10U, cfg_k3, sizeof(cfg_k3));
  assert(hal.recorded_scans_.size() == 2U);  // active + passive phases of bank 0
  assert(!hal.recorded_scans_[0].req.passive);
  assert(hal.recorded_scans_[0].req.active_min_ms == 18U);
  assert(hal.recorded_scans_[0].req.active_max_ms == 35U);
  // Reverse guard: active phase MUST NEVER contain any passive-only 2.4G (12..14) or DFS/UNII-4 5G channel
  const uint16_t passive_2g_forbidden = static_cast<uint16_t>((1U << 12) | (1U << 13) | (1U << 14));
  uint32_t passive_5g_forbidden = 0UL;
  for (uint8_t ch : {52, 56, 60, 64, 100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144, 169, 173, 177}) {
    passive_5g_forbidden |= channel5gMaskForChannel(ch);
  }
  assert((hal.recorded_scans_[0].req.bitmap.ghz_2_channels & passive_2g_forbidden) == 0U);
  assert((hal.recorded_scans_[0].req.bitmap.ghz_5_channels & passive_5g_forbidden) == 0UL);
  assert(hal.recorded_scans_[1].req.passive);
  assert(hal.recorded_scans_[1].req.passive_ms == 106U);  // Locked 106ms DFS inflection point

  // Advance across 3 K=3 sub-cycles and verify Bank A -> Bank B -> Bank C rotation (TDWR only on Bank C)
  hal.clearOutputs();
  eng.tick();  // Consumes Bank 0, launches Bank 1
  assert(hal.recorded_scans_.size() == 2U);
  assert((hal.recorded_scans_[1].req.bitmap.ghz_5_channels & channel5gMaskForChannel(104)) != 0UL);
  assert((hal.recorded_scans_[1].req.bitmap.ghz_5_channels & tdwr) == 0UL);

  hal.clearOutputs();
  eng.tick();  // Consumes Bank 1, launches Bank 2 (Bank C with TDWR 120..128)
  assert(hal.recorded_scans_.size() == 2U);
  assert((hal.recorded_scans_[1].req.bitmap.ghz_5_channels & tdwr) == tdwr);

  // Switch to PASSIVE_ONLY (Do No Harm): 0 active scans permitted
  hal.clearOutputs();
  const uint8_t cfg_pas[4] = {
      static_cast<uint8_t>(ScanCfgMode::PassiveOnly),
      static_cast<uint8_t>(kBandMask2G | kBandMask5G),
      0U,
      kScanCfgEmitSpecHist,
  };
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 11U, cfg_pas, sizeof(cfg_pas));
  assert(hal.recorded_scans_.size() == 1U);
  assert(hal.recorded_scans_[0].req.passive == true);
  assert(hal.recorded_scans_[0].req.passive_ms == 106U);
  printf("  [PASS] test_k3_interleaving_106ms_dfs_and_passive_only\n");
}

void test_spec_hist_120b_and_ap_stream() {
  MockHal hal;
  const uint8_t m1[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x01};
  const uint8_t m2[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x02};
  const uint8_t m3[6] = {0x10, 0x20, 0x30, 0x40, 0x50, 0x03};
  hal.canned_aps_.push_back(MockHal::makeAp(m1, "Lab2G", 6, -55, AuthMode::Wpa2Psk));
  hal.canned_aps_.push_back(MockHal::makeAp(m2, "Lab5G_UNII1", 36, -62, AuthMode::Wpa3Psk));
  hal.canned_aps_.push_back(MockHal::makeAp(m3, "Lab5G_DFS", 100, -70, AuthMode::Wpa2Wpa3Psk));

  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  enterActiveV2Uart(hal, eng);

  const uint8_t cfg[4] = {
      static_cast<uint8_t>(ScanCfgMode::FullK1),
      static_cast<uint8_t>(kBandMask2G | kBandMask5G),
      0U,
      kScanCfgEmitSpecHist,
  };
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 20U, cfg, sizeof(cfg));
  hal.now_ms_ += 110U;
  eng.tick();  // Consumes sweep, emits MSG_AP_NEW x3 and 120B MSG_SPEC_HIST

  auto frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  int ap_seen = 0;
  int spec_seen = 0;
  for (const auto& f : frames) {
    if (f.type == MsgType::ApNew) {
      ap_seen++;
      assert(f.payload_len >= 16U);
    } else if (f.type == MsgType::SpecHist) {
      spec_seen++;
      assert(f.payload_len == kSpecHistPayloadLen);  // Fixed 120 B inner payload
      // Bins_2G[5] = Ch6 (-55 dBm -> -55 + 128 = 73)
      const uint8_t ch6_peak = f.payload[6U + 5U * 3U];
      assert(ch6_peak == static_cast<uint8_t>(-55 + 128));
      // Bins_5G[0] = Ch36 (-62 dBm -> -62 + 128 = 66)
      const uint8_t ch36_peak = f.payload[45U + 0U * 3U];
      assert(ch36_peak == static_cast<uint8_t>(-62 + 128));
      // Bins_5G[8] = Ch100 (bit index 9 -> idx 8; -70 dBm -> 58)
      const uint8_t ch100_peak = f.payload[45U + 8U * 3U];
      assert(ch100_peak == static_cast<uint8_t>(-70 + 128));
    }
  }
  assert(ap_seen == 3);
  assert(spec_seen >= 1);
  printf("  [PASS] test_spec_hist_120b_and_ap_stream\n");
}

void test_four_level_qos_and_eapol_fragmentation() {
  // Verify O(1) EAPOL detector rejects encrypted & non-EAPOL data frames AND handles 4-Addr + QoS + HT-Control
  auto eapol_ok = makeQosEapolFrame(240U, false);
  auto eapol_enc = makeQosEapolFrame(100U, true);
  auto tcp_data = makeQosEapolFrame(100U, false);
  tcp_data[32] = 0x08U;  // EtherType 0x0800 IPv4
  tcp_data[33] = 0x00U;
  assert(isEapolDataFrame(eapol_ok.data(), eapol_ok.size()));
  assert(!isEapolDataFrame(eapol_enc.data(), eapol_enc.size()));
  assert(!isEapolDataFrame(tcp_data.data(), tcp_data.size()));

  // 4-Address WDS (ToDS|FromDS=0x03) + QoS (sub=8 -> fc0=0x88) + HT-Control (Order=0x80):
  // hdr_len = 24 + 6 + 2 + 4 = 36B; LLC/SNAP 8B + EAPOL 4B = 48B minimum
  std::vector<uint8_t> eapol_4addr_ht(48U, 0U);
  eapol_4addr_ht[0] = 0x88U;
  eapol_4addr_ht[1] = 0x83U;  // ToDS | FromDS | Order
  const uint8_t llc_eapol[8] = {0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00, 0x88, 0x8E};
  memcpy(eapol_4addr_ht.data() + 36U, llc_eapol, 8U);
  size_t eapol_off = 0U;
  assert(isEapolDataFrame(eapol_4addr_ht.data(), eapol_4addr_ht.size(), &eapol_off));
  assert(eapol_off == 44U);
  // Boundary truncations at 47B and 35B MUST be rejected
  assert(!isEapolDataFrame(eapol_4addr_ht.data(), 47U));
  assert(!isEapolDataFrame(eapol_4addr_ht.data(), 35U));

  // Verify SniffCh rejects channels disallowed by current country (US disallows Ch13)
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  enterActiveV2Uart(hal, eng);
  const uint8_t bad_ch13[4] = {
      static_cast<uint8_t>(ScanCfgMode::SniffCh), kBandMask2G, 13U, kScanCfgEmitEapol
  };
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 29U, bad_ch13, sizeof(bad_ch13));
  auto bad_ch_frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(bad_ch_frames.size() == 1U && bad_ch_frames[0].type == MsgType::Err &&
         bad_ch_frames[0].payload[2] == static_cast<uint8_t>(ErrCode::InvalidArg));
  assert(!hal.promiscuous_enabled_);

  // Enter SniffCh on Ch36 with EAPOL + Probes + SpecHist
  const uint8_t cfg[4] = {
      static_cast<uint8_t>(ScanCfgMode::SniffCh),
      kBandMask5G,
      36U,
      static_cast<uint8_t>(kScanCfgEmitSpecHist | kScanCfgEmitEapol | kScanCfgEmitProbes),
  };
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 30U, cfg, sizeof(cfg));
  assert(hal.promiscuous_enabled_ && hal.promiscuous_ch_ == 36U);
  assert(hal.promiscuous_data_eapol_);
  hal.clearOutputs();

  // Push >239B EAPOL frame (256B capped by SPSC ring) -> must fragment into 2 P0 slots & reassemble cleanly
  assert(hal.pushMockPromiscuousFrame(0x88U, 36U, -50, eapol_ok.data(), eapol_ok.size(), hal.now_ms_));
  eng.tick();
  auto frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  std::vector<uint8_t> reassembled;
  int eapol_frags = 0;
  for (const auto& f : frames) {
    if (f.type == MsgType::SniffEapol) {
      assert(f.payload_len > 7U);
      assert(readLe16(f.payload + 3U) == 256U);  // Ring-capped orig_len == 256B
      assert(readLe16(f.payload + 5U) == reassembled.size());
      reassembled.insert(reassembled.end(), f.payload + 7U, f.payload + f.payload_len);
      eapol_frags++;
    }
  }
  assert(eapol_frags == 2);
  assert((frames[0].flags & kFlagMoreFrags) != 0U);
  assert((frames[1].flags & kFlagFragCont) != 0U && (frames[1].flags & kFlagMoreFrags) == 0U);
  assert(reassembled.size() == 256U);
  assert(memcmp(reassembled.data(), eapol_ok.data(), 256U) == 0);

  // Test 4-level QoS watermarks:
  const uint8_t sta[6] = {0xAA, 0xBB, 0xCC, 0x01, 0x02, 0x03};
  const uint8_t ap_mac[6] = {0x22, 0x33, 0x44, 0x55, 0x66, 0x77};
  auto probe = makeProbeReqFrame(sta, "Home5G");
  auto beacon = makeBeaconFrame(ap_mac, "Cafe5G", 36U);

  // First seed beacon into AP table so subsequent beacon triggers P3 repeat path
  hal.clearOutputs();
  hal.promisc_queue_used_override_ = 0;
  assert(hal.pushMockPromiscuousFrame(0x80U, 36U, -60, beacon.data(), beacon.size(), hal.now_ms_));
  eng.tick();

  // Level P3 (used >= 10): repeated beacon (with >4dBm delta past dedupe) dropped, Probe passes
  hal.clearOutputs();
  hal.promisc_queue_used_override_ = 10;
  assert(hal.pushMockPromiscuousFrame(0x80U, 36U, -50, beacon.data(), beacon.size(), hal.now_ms_));
  assert(hal.pushMockPromiscuousFrame(0x40U, 36U, -55, probe.data(), probe.size(), hal.now_ms_));
  eng.tick();
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  bool saw_probe = false;
  bool saw_ap_repeat = false;
  for (const auto& f : frames) {
    if (f.type == MsgType::StaProbe) saw_probe = true;
    if (f.type == MsgType::ApNew) saw_ap_repeat = true;
  }
  assert(saw_probe && !saw_ap_repeat);

  // Level P2 (used >= 18): Probe dropped, SpecHist (P1) passes
  hal.clearOutputs();
  hal.promisc_queue_used_override_ = 18;
  hal.now_ms_ += 110U;
  assert(hal.pushMockPromiscuousFrame(0x40U, 36U, -55, probe.data(), probe.size(), hal.now_ms_));
  eng.tick();
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  saw_probe = false;
  bool saw_spec = false;
  for (const auto& f : frames) {
    if (f.type == MsgType::StaProbe) saw_probe = true;
    if (f.type == MsgType::SpecHist) saw_spec = true;
  }
  assert(!saw_probe && saw_spec);

  // Level P1 (used >= 26): SpecHist dropped, EAPOL (P0) still passes
  hal.clearOutputs();
  hal.promisc_queue_used_override_ = 26;
  hal.now_ms_ += 110U;
  assert(hal.pushMockPromiscuousFrame(0x88U, 36U, -50, eapol_ok.data(), 100U, hal.now_ms_));
  eng.tick();
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  saw_spec = false;
  bool saw_eapol = false;
  for (const auto& f : frames) {
    if (f.type == MsgType::SpecHist) saw_spec = true;
    if (f.type == MsgType::SniffEapol) saw_eapol = true;
  }
  assert(!saw_spec && saw_eapol);

  // Level P0 full (used >= 31): EAPOL dropped, but control PING/PONG & Heartbeat still pass!
  hal.clearOutputs();
  hal.promisc_queue_used_override_ = 31;
  assert(hal.pushMockPromiscuousFrame(0x88U, 36U, -50, eapol_ok.data(), 100U, hal.now_ms_));
  uint8_t tok[2] = {0x34, 0x12};
  sendV2(eng, kPortUart1, MsgType::Ping, 31U, tok, 2U);
  hal.now_ms_ += 500U;
  eng.tick();
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  bool saw_pong = false;
  bool saw_hb = false;
  saw_eapol = false;
  for (const auto& f : frames) {
    if (f.type == MsgType::Pong) saw_pong = true;
    if (f.type == MsgType::SniffEapol) saw_eapol = true;
    if (f.type == MsgType::Heartbeat) {
      saw_hb = true;
      assert(f.payload_len == 19U);
      // Verify all 4 QoS drop counters are non-zero and reported in heartbeat
      assert(readLe16(f.payload + 9U) >= 1U);   // drop_p0
      assert(readLe16(f.payload + 11U) >= 1U);  // drop_p1
      assert(readLe16(f.payload + 13U) >= 1U);  // drop_p2
      assert(readLe16(f.payload + 15U) >= 1U);  // drop_p3
    }
  }
  assert(saw_pong && saw_hb && !saw_eapol);
  printf("  [PASS] test_four_level_qos_and_eapol_fragmentation\n");
}

void test_controlled_tx_four_guards() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  enterActiveV2Uart(hal, eng);

  auto deauth = makeDeauthFrame();
  auto makeTxPayload = [&](uint8_t ch, const std::vector<uint8_t>& raw) {
    std::vector<uint8_t> pl(4U, 0U);
    pl[0] = ch;
    pl[1] = 0x01U;
    writeLe16(pl.data() + 2U, static_cast<uint16_t>(raw.size()));
    pl.insert(pl.end(), raw.begin(), raw.end());
    return pl;
  };

#if C5C_ENABLE_RESEARCH_TX
  // Guard 2: DFS channels (52..144) & passive channels (12..14, 169..177) MUST hard-fail ERR_DFS_LOCKOUT
  const uint8_t locked_chs[] = {12, 13, 14, 52, 64, 100, 120, 144, 169, 177};
  for (uint8_t ch : locked_chs) {
    hal.clearOutputs();
    auto pl = makeTxPayload(ch, deauth);
    sendV2(eng, kPortUart1, MsgType::TxRawFrame, 40U, pl.data(), pl.size());
    auto frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    assert(frames.size() == 1U && frames[0].type == MsgType::Err);
    assert(frames[0].payload[2] == static_cast<uint8_t>(ErrCode::DfsLockout));
    assert(hal.recorded_raw_tx_.empty());
  }

  // Guard 3a: Non-DFS Ch36 before arming -> ERR_NOT_ARMED
  hal.clearOutputs();
  auto pl36 = makeTxPayload(36U, deauth);
  sendV2(eng, kPortUart1, MsgType::TxRawFrame, 41U, pl36.data(), pl36.size());
  auto frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err);
  assert(frames[0].payload[2] == static_cast<uint8_t>(ErrCode::NotArmed));

  // Unsolicited TxArmConfirm without prior TxArmReq MUST be rejected (even with matching tag for 0)
  {
    uint8_t unsol[8];
    writeLe32(unsol, 0U);
    writeLe32(unsol + 4U, computeTxArmTag(0U));
    hal.clearOutputs();
    sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 39U, unsol, sizeof(unsol));
    auto uf = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    assert(uf.size() == 1U && uf[0].type == MsgType::Err &&
           uf[0].payload[2] == static_cast<uint8_t>(ErrCode::InvalidArg));
    assert(!eng.c5p().isTxArmed());
  }

  // Challenge-Response Arming: wrong tag rejected, valid tag arms 3000ms lease
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmReq, 42U);
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::TxArmChallenge && frames[0].payload_len == 7U);
  const uint32_t nonce = readLe32(frames[0].payload);
  assert(readLe16(frames[0].payload + 4U) == kC5pV2TxMaxLeaseMs);
  assert(frames[0].payload[6] == kC5pV2TxMaxFps);

  // Wrong tag -> ERR_INVALID_ARG
  hal.clearOutputs();
  uint8_t bad_confirm[8];
  writeLe32(bad_confirm, nonce);
  writeLe32(bad_confirm + 4U, computeTxArmTag(nonce) ^ 1UL);
  sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 43U, bad_confirm, sizeof(bad_confirm));
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err);
  assert(!eng.c5p().isTxArmed());

  // Re-request challenge and confirm with valid tag
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmReq, 44U);
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  const uint32_t nonce2 = readLe32(frames[0].payload);
  uint8_t ok_confirm[8];
  writeLe32(ok_confirm, nonce2);
  writeLe32(ok_confirm + 4U, computeTxArmTag(nonce2));
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 45U, ok_confirm, sizeof(ok_confirm));
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Ack);
  assert(eng.c5p().isTxArmed());

  // Replaying the same TxArmConfirm MUST be rejected (challenge_pending cleared)
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 46U, ok_confirm, sizeof(ok_confirm));
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
         frames[0].payload[2] == static_cast<uint8_t>(ErrCode::InvalidArg));

  // Even while ARMED, DFS/passive channels MUST still return ERR_DFS_LOCKOUT
  for (uint8_t ch : {uint8_t{52}, uint8_t{100}, uint8_t{144}, uint8_t{12}, uint8_t{169}}) {
    hal.clearOutputs();
    auto pldfs = makeTxPayload(ch, deauth);
    sendV2(eng, kPortUart1, MsgType::TxRawFrame, 47U, pldfs.data(), pldfs.size());
    frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
           frames[0].payload[2] == static_cast<uint8_t>(ErrCode::DfsLockout));
    assert(hal.recorded_raw_tx_.empty());
  }

  // Country fence: switch to DE (no UNII-3 Ch149) -> Ch149 rejected with ERR_DFS_LOCKOUT, then back to US
  {
    const uint8_t de_cc[2] = {'D', 'E'};
    hal.clearOutputs();
    sendV2(eng, kPortUart1, MsgType::CmdSetCountry, 48U, de_cc, 2U);
    frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    assert(frames.size() == 1U && frames[0].type == MsgType::Ack);

    hal.clearOutputs();
    auto pl149 = makeTxPayload(149U, deauth);
    sendV2(eng, kPortUart1, MsgType::TxRawFrame, 49U, pl149.data(), pl149.size());
    frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
           frames[0].payload[2] == static_cast<uint8_t>(ErrCode::DfsLockout));

    const uint8_t us_cc[2] = {'U', 'S'};
    sendV2(eng, kPortUart1, MsgType::CmdSetCountry, 49U, us_cc, 2U);
  }

  // validateRawTxFrameHeader full matrix: encrypted, Control, Reserved, QoS-Data, bad version, <24B, >242B
  {
    auto enc_frame = deauth;
    enc_frame[1] |= 0x40U;
    auto ctrl_frame = deauth;
    ctrl_frame[0] = 0xB4U;  // Type=1 (Control)
    auto rsv_frame = deauth;
    rsv_frame[0] = 0x0CU;   // Type=3 (Reserved)
    auto qos_data = deauth;
    qos_data[0] = 0x88U;    // Type=2, QoS Data (sub=8)
    auto bad_ver = deauth;
    bad_ver[0] = 0xC1U;     // Protocol version=1
    std::vector<uint8_t> too_short(23U, 0xC0U);
    too_short[0] = 0xC0U;
    too_short[1] = 0x00U;
    std::vector<uint8_t> too_long(243U, 0x00U);
    too_long[0] = 0xC0U;
    for (const auto& bad_f : {enc_frame, ctrl_frame, rsv_frame, qos_data, bad_ver, too_short}) {
      auto pl_bad = makeTxPayload(36U, bad_f);
      hal.clearOutputs();
      sendV2(eng, kPortUart1, MsgType::TxRawFrame, 49U, pl_bad.data(), pl_bad.size());
      frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
      assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
             frames[0].payload[2] == static_cast<uint8_t>(ErrCode::InvalidArg));
    }
    assert(!validateRawTxFrameHeader(too_long.data(), too_long.size()));
    auto non_qos_data = deauth;
    non_qos_data[0] = 0x08U;  // Type=2, Non-QoS Data (sub=0)
    assert(validateRawTxFrameHeader(non_qos_data.data(), non_qos_data.size()));
  }

  // Zero-DFS-leak guard: sniffing DFS Ch52 must refuse non-DFS Ch36 TX with ERR_BUSY
  {
    const uint8_t dfs_sniff[4] = {
        static_cast<uint8_t>(ScanCfgMode::SniffCh), kBandMask5G, 52U, kScanCfgEmitEapol
    };
    sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 49U, dfs_sniff, sizeof(dfs_sniff));
    hal.clearOutputs();
    sendV2(eng, kPortUart1, MsgType::TxRawFrame, 49U, pl36.data(), pl36.size());
    frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
           frames[0].payload[2] == static_cast<uint8_t>(ErrCode::Busy));
    assert(hal.recorded_raw_tx_.empty());
    // Stop DFS sniff & re-arm for rate-limit test
    sendV2(eng, kPortUart1, MsgType::CmdStop, 49U);
    hal.clearOutputs();
    sendV2(eng, kPortUart1, MsgType::TxArmReq, 49U);
    frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    const uint32_t n3 = readLe32(frames[0].payload);
    writeLe32(ok_confirm, n3);
    writeLe32(ok_confirm + 4U, computeTxArmTag(n3));
    sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 49U, ok_confirm, sizeof(ok_confirm));
  }

  // Guard 3b: Exactly 20 frames/s permitted on non-DFS 5GHz Ch36; 21st rejected with ERR_RATE_LIMIT
  for (int i = 0; i < 20; ++i) {
    hal.clearOutputs();
    sendV2(eng, kPortUart1, MsgType::TxRawFrame, static_cast<uint8_t>(50 + i), pl36.data(), pl36.size());
    frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    assert(frames.size() == 1U && frames[0].type == MsgType::Ack);
    assert(hal.recorded_raw_tx_.size() == 1U);
    assert(hal.recorded_raw_tx_[0].channel == 36U && hal.recorded_raw_tx_[0].en_sys_seq == true);
  }
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxRawFrame, 71U, pl36.data(), pl36.size());
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
         frames[0].payload[2] == static_cast<uint8_t>(ErrCode::RateLimit));

  // Anti-bypass regression: CmdStop + re-arm within same 1000ms window MUST NOT reset 20fps limiter!
  sendV2(eng, kPortUart1, MsgType::CmdStop, 71U);
  assert(!eng.c5p().isTxArmed());
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmReq, 71U);
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  {
    const uint32_t n_rearm = readLe32(frames[0].payload);
    writeLe32(ok_confirm, n_rearm);
    writeLe32(ok_confirm + 4U, computeTxArmTag(n_rearm));
    sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 71U, ok_confirm, sizeof(ok_confirm));
    assert(eng.c5p().isTxArmed());
  }
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxRawFrame, 71U, pl36.data(), pl36.size());
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
         frames[0].payload[2] == static_cast<uint8_t>(ErrCode::RateLimit));

  // Advance 1001ms (keep watchdog fed via heartbeat) -> rate window resets, frame passes
  hal.now_ms_ += 1001U;
  sendV2(eng, kPortUart1, MsgType::Heartbeat, 72U);
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxRawFrame, 73U, pl36.data(), pl36.size());
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Ack);

  // Inline lease expiry WITHOUT calling eng.tick() -> TxRawFrame handler itself MUST enforce 3000ms expiry
  hal.now_ms_ += 1200U;
  sendV2(eng, kPortUart1, MsgType::Heartbeat, 80U);
  hal.now_ms_ += 1200U;
  sendV2(eng, kPortUart1, MsgType::Heartbeat, 81U);
  hal.now_ms_ += 700U;  // Total 4101ms > 3000ms since re-arm, intentionally NO eng.tick()!
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxRawFrame, 85U, pl36.data(), pl36.size());
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
         frames[0].payload[2] == static_cast<uint8_t>(ErrCode::NotArmed));
  assert(!eng.c5p().isTxArmed());
  printf("  [PASS] test_controlled_tx_four_guards (RESEARCH_TX=1)\n");
#else
  // Guard 1 (Compile-time physical strip): 0xE0..0xE3 AND RadioCore::transmitRaw80211 must be disabled
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmReq, 42U);
  auto frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
         frames[0].payload[2] == static_cast<uint8_t>(ErrCode::Unsupported));

  uint8_t dummy_confirm[8] = {0};
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 42U, dummy_confirm, sizeof(dummy_confirm));
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
         frames[0].payload[2] == static_cast<uint8_t>(ErrCode::Unsupported));

  hal.clearOutputs();
  auto pl36 = makeTxPayload(36U, deauth);
  sendV2(eng, kPortUart1, MsgType::TxRawFrame, 43U, pl36.data(), pl36.size());
  frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  assert(frames.size() == 1U && frames[0].type == MsgType::Err &&
         frames[0].payload[2] == static_cast<uint8_t>(ErrCode::Unsupported));
  assert(!eng.radioMut().transmitRaw80211(36U, deauth.data(), deauth.size(), true));
  assert(hal.recorded_raw_tx_.empty());
  printf("  [PASS] test_controlled_tx_four_guards (RESEARCH_TX=0 stripped)\n");
#endif
}

void test_deadman_switch_and_frm_err_breaker() {
  MockHal hal;
  CompanionEngine eng(hal, hal, hal);
  eng.begin();
  enterActiveV2Uart(hal, eng);

  // Start sniffing + arm TX (if enabled)
  const uint8_t cfg[4] = {
      static_cast<uint8_t>(ScanCfgMode::SniffCh), kBandMask5G, 36U, kScanCfgEmitEapol
  };
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 90U, cfg, sizeof(cfg));
  assert(hal.promiscuous_enabled_);

#if C5C_ENABLE_RESEARCH_TX
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmReq, 91U);
  auto ch_frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  const uint32_t nonce = readLe32(ch_frames[0].payload);
  uint8_t confirm[8];
  writeLe32(confirm, nonce);
  writeLe32(confirm + 4U, computeTxArmTag(nonce));
  sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 92U, confirm, sizeof(confirm));
  assert(eng.c5p().isTxArmed());
#endif

  // Malformed COBS/CRC frames MUST NOT feed the 1500ms dead-man watchdog
  hal.now_ms_ += 800U;
  uint8_t bad_wire[16];
  size_t bwlen = encodeWireFrame(MsgType::Heartbeat, 0U, 99U, nullptr, 0U, bad_wire, sizeof(bad_wire));
  assert(bwlen > 2U);
  bad_wire[bwlen - 2U] ^= 0x01U;  // Corrupt CRC inside COBS body
  eng.feedBytes(kPortUart1, bad_wire, bwlen);
  hal.now_ms_ += 750U;  // Total 1550ms since last valid frame -> MUST trip dead-man switch
  eng.tick();
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Off);
  assert(!eng.c5p().isTxArmed());
  assert(!hal.promiscuous_enabled_);
  assert(!eng.isPortInRawStream(kPortUart1));
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  assert(!hal.isUartTxAttached());

  // Re-enter Active and inject 8 consecutive UART framing errors -> circuit breaker trips
  enterActiveV2Uart(hal, eng);
  for (uint8_t i = 0; i < kC5pV2MaxFrmErrs - 1U; ++i) {
    eng.notifyPortHardwareError(kPortUart1);
    assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Active);
  }
  eng.notifyPortHardwareError(kPortUart1);
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Off);
  assert(!eng.isPortInRawStream(kPortUart1));
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  assert(!hal.isUartTxAttached());

  // kPortUsb dead-man switch MUST NOT detach an attached UART1 TX
  sendStr(eng, kPortUart1, "C5+HELLO\n");
  assert(hal.isUartTxAttached());
  sendStr(eng, kPortUsb, "C5+HELLO\tv=2.0\thost=pc\n");
  sendStr(eng, kPortUsb, "C5+BAUD\t0\t0x1111\n");
  uint8_t usb_tok[2];
  writeLe16(usb_tok, 0x1111U);
  sendV2(eng, kPortUsb, MsgType::Ping, 1U, usb_tok, 2U);
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Active);
  hal.now_ms_ += kC5pV2HeartbeatTimeoutMs + 10U;
  eng.tick();
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Off);
  assert(hal.isUartTxAttached());
  printf("  [PASS] test_deadman_switch_and_frm_err_breaker\n");
}

void test_isolation_cross_proto_dual_port_and_tx_sweep_recovery() {
  MockHal hal;
  const uint8_t seed_mac[6] = {0xAA, 0x22, 0x33, 0x44, 0x55, 0x66};
  hal.canned_aps_.push_back(MockHal::makeAp(seed_mac, "Dual5G", 36, -58));
  CompanionEngine eng(hal, hal, hal);
  eng.begin();

  // 1. Stateless v1.0 C5+HELLO must detach scratch pool cleanly so QM never sees aliasing
  sendStr(eng, kPortUsb, "C5+HELLO\n");
  assert(eng.activeSessionProtocol() == ProtocolId::None);
  assert(!eng.c5p().isTxArmed());
  sendStr(eng, kPortUsb, "#HELLO\n");
  assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
  assert(!eng.c5p().isTxArmed());

  // 2. Dual-port port-sync guard: UART1 Negotiated interleaved with USB stateless C5+HELLO MUST NOT
  //    overwrite active_session_port_ (USB disconnect 5s must NOT kill UART1, while UART1 30s idle DOES)
  hal.usb_host_connected_ = true;
  sendStr(eng, kPortUart1, "C5+HELLO\tv=2.0\thost=adv\n");
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Negotiated);
  assert(hal.isUartTxAttached());
  sendStr(eng, kPortUsb, "C5+HELLO\n");
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Negotiated);
  // USB disconnect 5s must not tear down UART1 Negotiated session
  hal.usb_host_connected_ = false;
  hal.now_ms_ += kC5cRadioIdleOffMs + 100U;
  eng.tick();
  hal.now_ms_ += kC5cRadioIdleOffMs + 100U;
  eng.tick();
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Negotiated);
  // UART1 30s idle timeout MUST still cleanly exit UART1 Negotiated session & detach TX
  hal.now_ms_ += kC5cUartIdleQuietMs + 100U;
  eng.tick();
  assert(eng.c5p().v2State() == ProtoC5Plus::V2State::Off);
  assert(!hal.isUartTxAttached());
  hal.usb_host_connected_ = true;

  // 2b. UART1 Active @ 921600 + SniffCh EAPOL, then USB sends C5+HELLO\tv=2.0
  //     Must cleanly tear down UART1 RawStream, restore 115200, detach UART1 TX, and disable promiscuous/EAPOL
  enterActiveV2Uart(hal, eng);
  const uint8_t sniff_cfg[4] = {
      static_cast<uint8_t>(ScanCfgMode::SniffCh), kBandMask5G, 36U, kScanCfgEmitEapol
  };
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 100U, sniff_cfg, sizeof(sniff_cfg));
  assert(hal.promiscuous_enabled_ && hal.promiscuous_data_eapol_);
  assert(hal.portBaudRate(kPortUart1) == 921600U);

  sendStr(eng, kPortUsb, "C5+HELLO\tv=2.0\thost=pc\n");
  assert(!eng.isPortInRawStream(kPortUart1));
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  assert(!hal.isUartTxAttached());
  assert(!hal.promiscuous_enabled_);
  assert(!hal.promiscuous_data_eapol_);

  // 3. Cross-protocol switch from UART1 Active @ 921600 (+ armed TX) to USB QM #HELLO restores 115200,
  //    detaches UART1 TX to QUIET_HIZ, disarms TX, & clears EAPOL
  enterActiveV2Uart(hal, eng);
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 101U, sniff_cfg, sizeof(sniff_cfg));
#if C5C_ENABLE_RESEARCH_TX
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmReq, 102U);
  {
    auto chf = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
    uint32_t nn = readLe32(chf[0].payload);
    uint8_t cf[8];
    writeLe32(cf, nn);
    writeLe32(cf + 4U, computeTxArmTag(nn));
    sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 103U, cf, 8U);
    assert(eng.c5p().isTxArmed());
  }
#endif
  sendStr(eng, kPortUsb, "#HELLO\n");
  assert(eng.activeSessionProtocol() == ProtocolId::Quartermaster);
  assert(!eng.c5p().isTxArmed());
  assert(!eng.isPortInRawStream(kPortUart1));
  assert(hal.portBaudRate(kPortUart1) == kC5cUartDefaultBaud);
  assert(!hal.isUartTxAttached());
  assert(!hal.promiscuous_enabled_ && !hal.promiscuous_data_eapol_);

#if C5C_ENABLE_RESEARCH_TX
  // 4. Async continuous FAST_K3 sweep interrupted by TxRawFrame respects 250ms cooldown then auto-restarts
  hal.async_scan_mode_ = true;
  hal.async_auto_complete_ = false;
  enterActiveV2Uart(hal, eng);
  const uint8_t k3_cfg[4] = {
      static_cast<uint8_t>(ScanCfgMode::FastK3),
      static_cast<uint8_t>(kBandMask2G | kBandMask5G),
      0U,
      kScanCfgEmitSpecHist,
  };
  sendV2(eng, kPortUart1, MsgType::CmdScanCfg, 110U, k3_cfg, sizeof(k3_cfg));
  assert(eng.radio().isSweepInProgress());

  // Arm TX and send a frame on Ch36 while async sweep is in-flight
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxArmReq, 111U);
  auto ch_frames = decodeAllWireFrames(hal.raw_bytes_[kPortUart1]);
  const uint32_t nonce = readLe32(ch_frames[0].payload);
  uint8_t confirm[8];
  writeLe32(confirm, nonce);
  writeLe32(confirm + 4U, computeTxArmTag(nonce));
  sendV2(eng, kPortUart1, MsgType::TxArmConfirm, 112U, confirm, sizeof(confirm));

  auto deauth = makeDeauthFrame();
  std::vector<uint8_t> pl(4U, 0U);
  pl[0] = 36U;
  pl[1] = 0x01U;
  writeLe16(pl.data() + 2U, static_cast<uint16_t>(deauth.size()));
  pl.insert(pl.end(), deauth.begin(), deauth.end());
  hal.clearOutputs();
  sendV2(eng, kPortUart1, MsgType::TxRawFrame, 113U, pl.data(), pl.size());
  assert(hal.recorded_raw_tx_.size() == 1U);
  assert(!eng.radio().isSweepInProgress());

  // Within 250ms TX cooldown: must not thrash scan_start
  hal.now_ms_ += 50U;
  eng.tick();
  assert(!eng.radio().isSweepInProgress());

  // Past 250ms cooldown: MUST automatically relaunch continuous sweep instead of deadlocking
  hal.now_ms_ += 210U;
  eng.tick();
  assert(eng.radio().isSweepInProgress());
#endif
  printf("  [PASS] test_isolation_cross_proto_dual_port_and_tx_sweep_recovery\n");
}

}  // namespace

int main() {
  printf("Running C5C-V2-CORE host tests (fw=%s, RESEARCH_TX=%d)...\n",
         C5C_FW_VERSION,
         static_cast<int>(C5C_ENABLE_RESEARCH_TX));
  test_cobs_and_crc16_roundtrip_and_malformed();
  test_v1_compat_and_v2_2pc_stepdown();
  test_k3_interleaving_106ms_dfs_and_passive_only();
  test_spec_hist_120b_and_ap_stream();
  test_four_level_qos_and_eapol_fragmentation();
  test_controlled_tx_four_guards();
  test_deadman_switch_and_frm_err_breaker();
  test_isolation_cross_proto_dual_port_and_tx_sweep_recovery();
  printf("ALL C5C-V2-CORE TESTS PASSED.\n");
  return 0;
}
