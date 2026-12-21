#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../protocols/protocol_bundle.h"
#include "protocol_registry.h"
#include "radio_arbiter.h"
#include "radio_core.h"
#include "c5c_board_config.h"
#include "c5c_hal.h"
#include "c5c_protocol.h"
#include "serial_gate.h"
#include "settings_store.h"

namespace c5c {

// Protocol-agnostic companion bus & lifecycle orchestrator.
// Zero switch(proto), zero protocol-specific strcmp, zero dynamic heap allocation.
// Supports arbitrary C5C_ENABLE_PROTO_* compile-time subsets (including 0 compiled protocols)
// and runtime plugin registration via registryMut().
class CompanionEngine {
 public:
  CompanionEngine(IRadioHal& radio_hal,
                  ITransportHal& transport_hal,
                  ISystemHal& sys_hal,
                  ISettingsHal* settings_hal = nullptr);

  void begin();

  // Generalized PortId ingestion (0=USB-CDC, 1=UART1, 2..kC5cMaxPorts-1 reserved)
  void feedByte(PortId port, uint8_t byte);
  void feedBytes(PortId port, const uint8_t* data, size_t len);
  void notifyPortHardwareError(PortId port);

  // Backward-compatible Origin wrappers
  void feedByte(Origin origin, uint8_t byte) { feedByte(originToPort(origin), byte); }
  void feedBytes(Origin origin, const uint8_t* data, size_t len) {
    feedBytes(originToPort(origin), data, len);
  }
  void notifyUartHardwareError() { notifyPortHardwareError(kPortUart1); }

  // Periodic loop driver
  void tick();

  // Reserved promiscuous 802.11 management-frame fan-out to sniffer-capable adapters
  void onPromiscuousFrame(const PromiscuousFrame& frame);

  // Protocol-agnostic inspection & extension hooks
  ProtocolId lastProtocol() const { return last_protocol_; }
  ProtocolId activeSessionProtocol() const {
    return active_session_ ? active_session_->descriptor().id : ProtocolId::None;
  }
  bool isPortInRawStream(PortId port) const {
    return (port < kC5cMaxPorts) && (raw_stream_owner_[port] != nullptr);
  }
  bool isUsbClosedStandby() const { return usb_closed_standby_; }
  bool isRadioPowered() const { return radio_.isRadioPowered(); }

  const RadioCore& radio() const { return radio_; }
  RadioCore& radioMut() { return radio_; }
  const RadioArbiter& arbiter() const { return arbiter_; }
  const SettingsStore& settings() const { return settings_; }
  SettingsStore& settingsMut() { return settings_; }
  const ProtocolRegistry& registry() const { return registry_; }
  ProtocolRegistry& registryMut() { return registry_; }
  const ProtocolBundle& bundle() const { return bundle_; }
  ProtocolBundle& bundleMut() { return bundle_; }
  IProtocolAdapter* adapterById(ProtocolId id) const { return registry_.findById(id); }

  // Compile-time guarded convenience accessors for enabled built-in adapters
#if C5C_ENABLE_PROTO_EVIL
  const ProtoEvil& evil() const { return bundle_.evil(); }
#endif
#if C5C_ENABLE_PROTO_QM
  const ProtoQuartermaster& qm() const { return bundle_.qm(); }
#endif
#if C5C_ENABLE_PROTO_PORKCHOP
  const ProtoPorkchop& porkchop() const { return bundle_.porkchop(); }
#endif
#if C5C_ENABLE_PROTO_C5P
  const ProtoC5Plus& c5p() const { return bundle_.c5p(); }
#endif
#if C5C_ENABLE_PROTO_MARAUDER
  const ProtoMarauderLite& marauder() const { return bundle_.marauder(); }
#endif

 private:
  static void onPromiscuousTrampoline(const PromiscuousFrame& frame, void* ctx);
  bool handleSync2wControlLine(PortId port,
                               const char* line,
                               size_t len,
                               bool port_was_attached);
  void cleanupUart1AfterSync2wExit();
  void dispatchLine(PortId port, const char* line, size_t len);
  void applyDispatchEffect(PortId port,
                           IProtocolAdapter* adapter,
                           const DispatchEffect& effect,
                           bool is_raw_byte = false);
  void restoreUartDefaultBaudIfNeeded();
  void exitActiveSession(bool detach_uart_if_leaving = true);
  void clearRawStreamOwner(IProtocolAdapter* adapter);
  void updateEspNowArbitration();
  void updateRadioPowerState(uint32_t now);

  ITransportHal&     transport_;
  ISystemHal&        sys_;
  RadioCore          radio_;
  RadioArbiter       arbiter_;
  SettingsStore      settings_;
  SessionScratchPool session_pool_;
  ProtocolRegistry   registry_;
  ProtocolBundle     bundle_;

  LineAccumulator    port_acc_[kC5cMaxPorts];
  IProtocolAdapter*  raw_stream_owner_[kC5cMaxPorts];
  IProtocolAdapter*  active_session_;
  PortId             active_session_port_;

  ProtocolId         last_protocol_;
  uint32_t           last_uart_cmd_ms_;
  bool               usb_host_seen_;
  bool               usb_disconnect_pending_;
  bool               usb_closed_standby_;
  uint32_t           usb_disconnected_since_ms_;
  uint32_t           last_radio_activity_ms_;
};

}  // namespace c5c
