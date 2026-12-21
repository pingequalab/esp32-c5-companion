#include "companion_engine.h"

#include "sync2w_codec.h"

namespace c5c {

CompanionEngine::CompanionEngine(IRadioHal& radio_hal,
                                 ITransportHal& transport_hal,
                                 ISystemHal& sys_hal,
                                 ISettingsHal* settings_hal)
    : transport_(transport_hal),
      sys_(sys_hal),
      radio_(radio_hal, sys_hal),
      arbiter_(),
      settings_(settings_hal),
      session_pool_(),
      registry_(),
      bundle_(radio_, transport_hal, sys_hal, &arbiter_, &settings_),
      active_session_(nullptr),
      active_session_port_(kPortUsb),
      last_protocol_(ProtocolId::None),
      last_uart_cmd_ms_(0),
      usb_host_seen_(false),
      usb_disconnect_pending_(false),
      usb_closed_standby_(false),
      usb_disconnected_since_ms_(0),
      last_radio_activity_ms_(0) {
  for (size_t p = 0; p < kC5cMaxPorts; ++p) {
    raw_stream_owner_[p] = nullptr;
  }
  bundle_.registerAll(registry_);
}

void CompanionEngine::begin() {
  if (active_session_) active_session_->onSessionExit();
  for (size_t p = 0; p < kC5cMaxPorts; ++p) {
    port_acc_[p].reset();
    raw_stream_owner_[p] = nullptr;
  }
  active_session_ = nullptr;
  active_session_port_ = kPortUsb;
  session_pool_.clear();
  arbiter_.reset();
  radio_.reset();

  // Load persisted v2 settings (or migrate legacy individual LED keys) before adapter reset
  const bool loaded_persisted = settings_.load();
  radio_.setCountry(settings_.data().country);
  if (loaded_persisted) {
    (void)sys_.saveLedConfig(SettingsStore::extractLedConfig(settings_.data()));
  }

  for (size_t i = 0; i < registry_.count(); ++i) {
    IProtocolAdapter* adapter = registry_.at(i);
    if (adapter) {
      adapter->reset();
    }
  }
  last_protocol_ = ProtocolId::None;
  last_uart_cmd_ms_ = 0;
  usb_host_seen_ = transport_.isUsbHostConnected();
  usb_disconnect_pending_ = false;
  usb_closed_standby_ = false;
  usb_disconnected_since_ms_ = 0;
  last_radio_activity_ms_ = sys_.millisNow();
  updateEspNowArbitration();

  // Enforce QUIET_HIZ and default 115200 baud at boot on shared-bus Cap hardware
  if (transport_.isSync2wActive()) {
    transport_.exitSync2w();
  }
#if C5C_UART1_QUIET_HIZ
  transport_.uartTxDetach();
#endif
  restoreUartDefaultBaudIfNeeded();

  // Wire lock-free promiscuous SPSC drain callback into Engine fan-out (main loop only)
  radio_.setPromiscuousCallback(&CompanionEngine::onPromiscuousTrampoline, this);

  // Boot banner goes to USB-CDC only (never touches UART1; no-op if Evil compiled out)
  bundle_.emitBootBannerUsb();
}

void CompanionEngine::onPromiscuousTrampoline(const PromiscuousFrame& frame, void* ctx) {
  if (!ctx) return;
  static_cast<CompanionEngine*>(ctx)->onPromiscuousFrame(frame);
}

void CompanionEngine::restoreUartDefaultBaudIfNeeded() {
  if (transport_.portBaudRate(kPortUart1) != kC5cUartDefaultBaud) {
    if (transport_.isUartTxAttached()) {
      transport_.uartTxFlush();
    }
    if (transport_.setPortBaudRate(kPortUart1, kC5cUartDefaultBaud)) {
      port_acc_[kPortUart1].reset();
    }
  }
}

void CompanionEngine::notifyPortHardwareError(PortId port) {
  if (port >= kC5cMaxPorts) return;
  if (raw_stream_owner_[port] != nullptr) {
    IProtocolAdapter* owner = raw_stream_owner_[port];
    DispatchEffect effect;
    owner->onPortHardwareError(port, effect);
    applyDispatchEffect(port, owner, effect, true);
    return;
  }
  port_acc_[port].markHardwareError();
}

void CompanionEngine::clearRawStreamOwner(IProtocolAdapter* adapter) {
  if (!adapter) return;
  for (size_t p = 0; p < kC5cMaxPorts; ++p) {
    if (raw_stream_owner_[p] == adapter) {
      raw_stream_owner_[p] = nullptr;
      port_acc_[p].reset();
    }
  }
}

void CompanionEngine::exitActiveSession(bool detach_uart_if_leaving) {
  if (!active_session_) return;
  IProtocolAdapter* prev = active_session_;
  const ProtocolId prev_id = prev->descriptor().id;
  const PortId prev_port = active_session_port_;
  active_session_ = nullptr;
  active_session_port_ = kPortUsb;
  clearRawStreamOwner(prev);
  radio_.abortSweepByOwner(prev_id);
  prev->onSessionExit();
  if (!prev->isRadioBusy()) {
    arbiter_.release(prev_id);
  }
  session_pool_.clear();
  if (raw_stream_owner_[kPortUart1] == nullptr) {
    restoreUartDefaultBaudIfNeeded();
  }
  if (detach_uart_if_leaving && prev_port == kPortUart1 && transport_.isUartTxAttached()) {
    transport_.uartTxFlush();
    transport_.uartTxDetach();
  }
}

void CompanionEngine::updateEspNowArbitration() {
  bool busy = usb_closed_standby_ || (active_session_ != nullptr) || !arbiter_.canRunBackground();
  if (!busy) {
    for (size_t i = 0; i < registry_.count(); ++i) {
      IProtocolAdapter* adapter = registry_.at(i);
      if (adapter && adapter->isRadioBusy()) {
        busy = true;
        break;
      }
    }
  }
  radio_.setEspNowPaused(busy);
}

void CompanionEngine::updateRadioPowerState(uint32_t now) {
  const bool usb_conn = transport_.isUsbHostConnected();
  if (usb_conn) {
    usb_host_seen_ = true;
    usb_disconnect_pending_ = false;
    // Keep usb_closed_standby_ latched until the host sends a real command so background
    // Evil cannot spuriously wake RF and block the first #HELLO on port re-open.
  } else if (usb_host_seen_ && !usb_closed_standby_) {
    if (!usb_disconnect_pending_) {
      usb_disconnect_pending_ = true;
      usb_disconnected_since_ms_ = now;
    } else if ((now - usb_disconnected_since_ms_) >= kC5cRadioIdleOffMs) {
      if (active_session_ && active_session_port_ == kPortUsb) {
        exitActiveSession();
      }
      // Abort only USB-originated or background sweeps so an in-flight UART1 scan is never disrupted
      if (radio_.isSweepInProgress() &&
          (radio_.sweepPort() == kPortUsb || arbiter_.canRunBackground())) {
        radio_.abortSweep();
      }
      usb_closed_standby_ = true;
      usb_disconnect_pending_ = false;
      updateEspNowArbitration();
    }
  }

  const uint32_t disabled_mask = settings_.data().disabled_proto_mask;
  bool want_radio = !arbiter_.canRunBackground() || radio_.isSweepInProgress();
  if (!want_radio) {
    for (size_t i = 0; i < registry_.count(); ++i) {
      IProtocolAdapter* adapter = registry_.at(i);
      if (!adapter) continue;
      if (!ProtocolRegistry::isEnabled(adapter->descriptor(), disabled_mask) &&
          adapter != active_session_) {
        continue;
      }
      if (adapter->isRadioBusy()) {
        want_radio = true;
        break;
      }
      if (!usb_closed_standby_ && !active_session_ && adapter->wantsBackgroundRadio()) {
        want_radio = true;
        break;
      }
    }
  }

  if (want_radio) {
    last_radio_activity_ms_ = now;
  } else if (usb_closed_standby_ || (now - last_radio_activity_ms_) >= kC5cRadioIdleOffMs) {
    (void)radio_.setRadioPower(false);
  }
}

void CompanionEngine::applyDispatchEffect(PortId port,
                                          IProtocolAdapter* adapter,
                                          const DispatchEffect& effect,
                                          bool is_raw_byte) {
  bool exited_raw = false;
  if (effect.exit_raw_stream && port < kC5cMaxPorts && raw_stream_owner_[port] == adapter) {
    raw_stream_owner_[port] = nullptr;
    port_acc_[port].reset();
    exited_raw = true;
  } else if (effect.enter_raw_stream && port < kC5cMaxPorts && adapter &&
             ((adapter->descriptor().capabilities & kProtoCapRawStream) != 0U)) {
    raw_stream_owner_[port] = adapter;
    port_acc_[port].reset();
  }

  if (effect.request_quiet) {
    if (transport_.isSync2wActive()) {
      cleanupUart1AfterSync2wExit();
      transport_.exitSync2w();
    } else {
      transport_.uartTxFlush();
      transport_.uartTxDetach();
      if (raw_stream_owner_[kPortUart1] != nullptr) {
        raw_stream_owner_[kPortUart1] = nullptr;
        port_acc_[kPortUart1].reset();
      }
    }
    restoreUartDefaultBaudIfNeeded();
  } else {
    if (port == kPortUart1 && transport_.isUartTxAttached() && (!is_raw_byte || exited_raw)) {
      transport_.uartTxFlush();
    }
    if (effect.request_baud_rate > 0U && port < kC5cMaxPorts) {
      if (port == kPortUart1 && transport_.isUartTxAttached()) {
        transport_.uartTxFlush();
      }
      if (transport_.setPortBaudRate(port, effect.request_baud_rate)) {
        port_acc_[port].reset();
      } else if (effect.enter_raw_stream) {
        exitActiveSession(port != kPortUart1);
        updateEspNowArbitration();
        return;
      }
    }
  }

  if (effect.request_bg_resume) {
    // Only release foreground / one-shot leases; never release an active Background lease (e.g. Evil async slice).
    if (adapter && !adapter->isRadioBusy() &&
        arbiter_.currentOwner() == adapter->descriptor().id &&
        static_cast<uint8_t>(arbiter_.currentPriority()) >
            static_cast<uint8_t>(RadioPriority::Background)) {
      arbiter_.release(adapter->descriptor().id);
    }
    if (active_session_ && !active_session_->isRadioBusy() &&
        arbiter_.currentOwner() == active_session_->descriptor().id &&
        static_cast<uint8_t>(arbiter_.currentPriority()) >
            static_cast<uint8_t>(RadioPriority::Background)) {
      arbiter_.release(active_session_->descriptor().id);
    }
  }

  if (active_session_ && !active_session_->isSessionActive()) {
    exitActiveSession();
  }

  updateEspNowArbitration();
}

void CompanionEngine::feedByte(PortId port, uint8_t byte) {
  if (port >= kC5cMaxPorts) return;

  if (raw_stream_owner_[port] != nullptr) {
    IProtocolAdapter* owner = raw_stream_owner_[port];
    if (!ProtocolRegistry::isEnabled(owner->descriptor(), settings_.data().disabled_proto_mask)) {
      raw_stream_owner_[port] = nullptr;
      port_acc_[port].reset();
      if (active_session_ == owner) {
        exitActiveSession();
      }
      updateEspNowArbitration();
    } else {
      const uint32_t raw_now = sys_.millisNow();
      if (port == kPortUart1) {
        last_uart_cmd_ms_ = raw_now;
      }
      last_radio_activity_ms_ = raw_now;
      DispatchEffect effect;
      owner->onRawByte(port, byte, effect);
      applyDispatchEffect(port, owner, effect, true);
      return;
    }
  }

  char line[kC5cMaxLineBytes];
  size_t len = 0;
  if (port_acc_[port].feedByte(byte, line, sizeof(line), &len)) {
    dispatchLine(port, line, len);
  }
}

void CompanionEngine::feedBytes(PortId port, const uint8_t* data, size_t len) {
  if (!data || port >= kC5cMaxPorts) return;
  for (size_t i = 0; i < len; ++i) {
    feedByte(port, data[i]);
  }
}

void CompanionEngine::cleanupUart1AfterSync2wExit() {
  if (raw_stream_owner_[kPortUart1] != nullptr) {
    raw_stream_owner_[kPortUart1] = nullptr;
  }
  port_acc_[kPortUart1].reset();
  if (active_session_ && active_session_port_ == kPortUart1) {
    exitActiveSession(false);
  }
  updateEspNowArbitration();
}

bool CompanionEngine::handleSync2wControlLine(PortId port,
                                              const char* line,
                                              size_t len,
                                              bool port_was_attached) {
  uint8_t mode = 0U;
  const Sync2wCmdParse parsed = Sync2WireCodec::parseControlCommand(line, len, &mode);
  if (parsed == Sync2wCmdParse::NotSync2w) {
    return false;
  }

  char ack[96];
  if (port == kPortUsb) {
    const size_t n = Sync2WireCodec::formatAckLine(ack, sizeof(ack), "err", "port");
    if (n > 0U) {
      transport_.writeLinePort(kPortUsb, ack, n);
    }
    return true;
  }
  if (port != kPortUart1) {
    return true;
  }

  // Layer 3 & 4 QUIET_HIZ gate: malformed or bad-checksum #SYNC2W lines on detached UART1
  // MUST be silently ignored without waking GPIO7 TX.
  if (parsed != Sync2wCmdParse::Valid) {
    if (port_was_attached) {
      const char* reason =
          (parsed == Sync2wCmdParse::InvalidChecksum) ? "csum" : "arg";
      const size_t n = Sync2WireCodec::formatAckLine(ack, sizeof(ack), "err", reason);
      if (n > 0U) {
        transport_.writeLinePort(kPortUart1, ack, n);
        if (!transport_.isSync2wActive()) {
          transport_.uartTxFlush();
        }
      }
    }
    return true;
  }

  // Quietly ignore #SYNC2W,0*7E when already in QUIET_HIZ without mutating idle/USB standby state
  if (mode == 0U && !transport_.isSync2wActive() && !port_was_attached) {
    return true;
  }

  const uint32_t now = sys_.millisNow();
  last_uart_cmd_ms_ = now;
  last_radio_activity_ms_ = now;
  if (!transport_.isUsbHostConnected()) {
    usb_host_seen_ = false;
    usb_disconnect_pending_ = false;
  }
  if (usb_closed_standby_) {
    usb_closed_standby_ = false;
  }

  if (mode == 1U) {
    if (transport_.isSync2wActive()) {
      const size_t n = Sync2WireCodec::formatAckLine(ack, sizeof(ack), "ok", "1");
      if (n > 0U) {
        transport_.writeLinePort(kPortUart1, ack, n);
      }
      return true;
    }

    // Pre-check hardware SYNC-2W capability BEFORE emitting ok,1 so unsupported boards/hosts
    // receive an unambiguous err,hw and never switch away from UART on a false ok,1.
    if (!transport_.canEnterSync2w()) {
      transport_.uartTxAttach();
      const size_t err_len = Sync2WireCodec::formatAckLine(ack, sizeof(ack), "err", "hw");
      if (err_len > 0U) {
        transport_.writeLinePort(kPortUart1, ack, err_len);
        transport_.uartTxFlush();
      }
      if (!port_was_attached) {
        transport_.uartTxDetach();
      }
      return true;
    }

    transport_.uartTxAttach();
    const size_t ok_len = Sync2WireCodec::formatAckLine(ack, sizeof(ack), "ok", "1");
    if (ok_len > 0U) {
      transport_.writeLinePort(kPortUart1, ack, ok_len);
      transport_.uartTxFlush();
    }
    if (!transport_.enterSync2w()) {
      // enterSync2w() rollback restores QUIET_HIZ -> re-attach TX explicitly so err,hw is emitted
      transport_.uartTxAttach();
      const size_t err_len = Sync2WireCodec::formatAckLine(ack, sizeof(ack), "err", "hw");
      if (err_len > 0U) {
        transport_.writeLinePort(kPortUart1, ack, err_len);
        transport_.uartTxFlush();
      }
      if (!port_was_attached) {
        transport_.uartTxDetach();
      }
      return true;
    }
    port_acc_[kPortUart1].reset();
    return true;
  }

  // mode == 0U (#SYNC2W,0*7E): graceful downgrade to 115200 UART1 + QUIET_HIZ
  if (transport_.isSync2wActive()) {
    cleanupUart1AfterSync2wExit();
    transport_.exitSync2w();
    restoreUartDefaultBaudIfNeeded();
    return true;
  }
  const size_t ok_len = Sync2WireCodec::formatAckLine(ack, sizeof(ack), "ok", "0");
  if (ok_len > 0U) {
    transport_.writeLinePort(kPortUart1, ack, ok_len);
    transport_.uartTxFlush();
  }
  transport_.uartTxDetach();
  return true;
}

void CompanionEngine::dispatchLine(PortId port, const char* line, size_t len) {
  const bool port_was_attached =
      (port == kPortUart1)
          ? (transport_.isSync2wActive() || transport_.isUartTxAttached())
          : true;

  if (active_session_ && !active_session_->isSessionActive()) {
    exitActiveSession();
  }

  // Protocol-agnostic SYNC-2W v1 transport upgrade/downgrade gate runs before protocol routing
  // so all 5 protocols (and arbitrary compile-time subsets) work transparently over SYNC-2W.
  if (handleSync2wControlLine(port, line, len, port_was_attached)) {
    return;
  }

  const ProtocolId active_id =
      active_session_ ? active_session_->descriptor().id : ProtocolId::None;
  const uint32_t disabled_mask = settings_.data().disabled_proto_mask;

  MatchResult match_res = MatchResult::NoMatch;
  IProtocolAdapter* matched = registry_.findMatch(
      line, len, active_id, port, disabled_mask, &match_res);

  // Quietly ignore unrecognized UART1 traffic so non-C5 host traffic/SPI glitches
  // never wake GPIO7 TX from QUIET_HIZ.
  if (!matched || match_res == MatchResult::NoMatch) {
    if (port == kPortUsb) {
      static const char kUnknown[] = "Unknown command. Type HELP.\n";
      transport_.writeLinePort(kPortUsb, kUnknown, sizeof(kUnknown) - 1U);
    }
    return;
  }

  const uint32_t now = sys_.millisNow();
  // Only track USB disconnect edge when HWCDC actually reports DTR/CDC connected (never
  // force usb_host_seen_=true on DTR-less USB clients or !ARDUINO_USB_CDC_ON_BOOT builds).
  if (port == kPortUsb && transport_.isUsbHostConnected()) {
    usb_host_seen_ = true;
    usb_disconnect_pending_ = false;
  } else if (port == kPortUart1 && !transport_.isUsbHostConnected()) {
    // UART1 takeover when USB is disconnected restores full top-port autonomy (ADV hot switch).
    usb_host_seen_ = false;
    usb_disconnect_pending_ = false;
  }
  if (usb_closed_standby_) {
    usb_closed_standby_ = false;
  }
  last_radio_activity_ms_ = now;

  // Two-step QUIET check BEFORE attaching UART1 TX:
  // If UART1 TX is already detached (QUIET_HIZ) and a MatchQuiet command arrives,
  // do NOT re-attach TX so adapters emit 0 bytes and stay silent.
  if (port == kPortUart1) {
    last_uart_cmd_ms_ = now;
    if (match_res != MatchResult::MatchQuiet) {
      transport_.uartTxAttach();
    }
  }

  // Stop any competing foreground session on cross-protocol switch, or when an ASCII command on
  // another port takes over a session that currently owns a RawStream on its original port.
  const bool raw_port_handover =
      (active_session_ == matched) && (active_session_port_ != port) &&
      (active_session_port_ < kC5cMaxPorts) &&
      (raw_stream_owner_[active_session_port_] == matched);
  if (active_session_ && (active_session_ != matched || raw_port_handover)) {
    exitActiveSession(port != kPortUart1);
  }

  const ProtocolDescriptor& desc = matched->descriptor();
  const bool is_session_proto = (desc.capabilities & kProtoCapSession) != 0U;
  const bool was_already_active_session = (active_session_ == matched) && matched->isSessionActive();
  if (is_session_proto) {
    if (active_session_ != matched) {
      session_pool_.clear();
      active_session_ = matched;
      active_session_port_ = port;
      matched->onSessionEnter(port, session_pool_.bytes, sizeof(session_pool_.bytes));
    } else {
      const PortId pinned = matched->sessionPort();
      active_session_port_ = (pinned < kC5cMaxPorts) ? pinned : port;
    }
  }

  last_protocol_ = desc.id;

  LineContext ctx;
  ctx.port = port;
  ctx.line = line;
  ctx.len = len;
  ctx.now_ms = now;
  ctx.port_tx_attached = port_was_attached;
  ctx.is_active_session = was_already_active_session;

  DispatchEffect effect;
  matched->handleLine(ctx, effect);

  // Keep engine's active_session_port_ strictly synced with port-pinned adapters (e.g. C5+ v2.0)
  if (is_session_proto && active_session_ == matched && matched->isSessionActive()) {
    const PortId pinned = matched->sessionPort();
    if (pinned < kC5cMaxPorts) {
      active_session_port_ = pinned;
    }
  }

  // If a session-capable adapter handled a stateless one-shot command (e.g. C5+ v1.0 C5+HELLO /
  // C5+SCAN) without activating a session, detach its scratch pool pointer via onSessionExit()
  // without aborting its OneShotScan sweep or arbiter lease.
  if (is_session_proto && !was_already_active_session &&
      active_session_ == matched && !matched->isSessionActive()) {
    matched->onSessionExit();
    active_session_ = nullptr;
    active_session_port_ = kPortUsb;
    session_pool_.clear();
  }

  applyDispatchEffect(port, matched, effect);
}

void CompanionEngine::tick() {
  const uint32_t now = sys_.millisNow();
  const uint32_t disabled_mask = settings_.data().disabled_proto_mask;

  // Poll SYNC-2W hardware exit pulse, 30s frame heartbeat watchdog, and idle TX priming
  if (transport_.pollSync2w(now)) {
    cleanupUart1AfterSync2wExit();
    restoreUartDefaultBaudIfNeeded();
  }

  // Drive non-blocking async scan state machine first so completed sweeps are consumed immediately
  radio_.tickSweep(now);

  // Drain lock-free promiscuous SPSC ring on the main loop (bounded burst protects serial latency)
  (void)radio_.drainPromiscuousFrames(kC5cPromiscDrainBurst);

  // Auto-detach UART1 TX (QUIET_HIZ) & restore default 115200 baud after 30s idle
  // unless an active UART1 adapter blocks idle quiet (SYNC-2W uses its own 30s frame watchdog).
  if (!transport_.isSync2wActive()) {
    const bool need_quiet_check =
#if C5C_UART1_QUIET_HIZ
        transport_.isUartTxAttached() ||
#endif
        (transport_.portBaudRate(kPortUart1) != kC5cUartDefaultBaud);
    if (need_quiet_check) {
      bool blocked = false;
      for (size_t i = 0; i < registry_.count(); ++i) {
        IProtocolAdapter* adapter = registry_.at(i);
        if (adapter && adapter->blocksIdleQuiet()) {
          blocked = true;
          break;
        }
      }
      if (!blocked && (now - last_uart_cmd_ms_) >= kC5cUartIdleQuietMs) {
#if C5C_UART1_QUIET_HIZ
        if (transport_.isUartTxAttached()) {
          transport_.uartTxDetach();
        }
#endif
        if (raw_stream_owner_[kPortUart1] != nullptr) {
          raw_stream_owner_[kPortUart1] = nullptr;
          port_acc_[kPortUart1].reset();
        }
        if (active_session_ && active_session_port_ == kPortUart1) {
          exitActiveSession();
        }
        restoreUartDefaultBaudIfNeeded();
      }
    }
  }

  // Phase 1: tick foreground / non-background adapters first so session timeouts update arbiter
  for (size_t i = 0; i < registry_.count(); ++i) {
    IProtocolAdapter* adapter = registry_.at(i);
    if (!adapter) continue;
    const ProtocolDescriptor& desc = adapter->descriptor();
    if ((desc.capabilities & kProtoCapBackground) != 0U) continue;
    if (!ProtocolRegistry::isEnabled(desc, disabled_mask) && adapter != active_session_) {
      continue;
    }
    DispatchEffect effect;
    adapter->onTickEffect(now, effect);
    if (effect.request_quiet || effect.request_bg_resume ||
        effect.enter_raw_stream || effect.exit_raw_stream ||
        effect.request_baud_rate > 0U) {
      PortId eff_port = active_session_port_;
      for (size_t p = 0; p < kC5cMaxPorts; ++p) {
        if (raw_stream_owner_[p] == adapter) {
          eff_port = static_cast<PortId>(p);
          break;
        }
      }
      applyDispatchEffect(eff_port, adapter, effect, true);
    }
  }

  if (active_session_ && !active_session_->isSessionActive()) {
    exitActiveSession();
  }
  updateEspNowArbitration();

  // Phase 2: tick background adapters (e.g., Evil wardriving/ESP-NOW) when enabled
  for (size_t i = 0; i < registry_.count(); ++i) {
    IProtocolAdapter* adapter = registry_.at(i);
    if (!adapter) continue;
    const ProtocolDescriptor& desc = adapter->descriptor();
    if ((desc.capabilities & kProtoCapBackground) == 0U) continue;
    if (!ProtocolRegistry::isEnabled(desc, disabled_mask)) continue;
    adapter->onTick(now);
  }

  updateEspNowArbitration();
  updateRadioPowerState(sys_.millisNow());
}

void CompanionEngine::onPromiscuousFrame(const PromiscuousFrame& frame) {
  const uint32_t disabled_mask = settings_.data().disabled_proto_mask;
  for (size_t i = 0; i < registry_.count(); ++i) {
    IProtocolAdapter* adapter = registry_.at(i);
    if (!adapter) continue;
    const ProtocolDescriptor& desc = adapter->descriptor();
    if ((desc.capabilities & kProtoCapSniffer) == 0U) continue;
    if (!ProtocolRegistry::isEnabled(desc, disabled_mask)) continue;
    adapter->onPromiscuousFrame(frame);
  }
}

}  // namespace c5c
