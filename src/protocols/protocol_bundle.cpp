#include "protocol_bundle.h"

namespace c5c {

ProtocolBundle::ProtocolBundle(RadioCore& radio,
                               ITransportHal& transport,
                               ISystemHal& sys,
                               RadioArbiter* arbiter,
                               SettingsStore* settings)
#if C5C_ENABLE_PROTO_EVIL || C5C_ENABLE_PROTO_QM || C5C_ENABLE_PROTO_PORKCHOP || \
    C5C_ENABLE_PROTO_C5P || C5C_ENABLE_PROTO_MARAUDER
    :
#endif
#if C5C_ENABLE_PROTO_EVIL
      evil_(radio, transport, sys, arbiter, settings)
#if C5C_ENABLE_PROTO_QM || C5C_ENABLE_PROTO_PORKCHOP || C5C_ENABLE_PROTO_C5P || C5C_ENABLE_PROTO_MARAUDER
      ,
#endif
#endif
#if C5C_ENABLE_PROTO_QM
      qm_(radio, transport, sys, arbiter, settings)
#if C5C_ENABLE_PROTO_PORKCHOP || C5C_ENABLE_PROTO_C5P || C5C_ENABLE_PROTO_MARAUDER
      ,
#endif
#endif
#if C5C_ENABLE_PROTO_PORKCHOP
      porkchop_(radio, transport, arbiter)
#if C5C_ENABLE_PROTO_C5P || C5C_ENABLE_PROTO_MARAUDER
      ,
#endif
#endif
#if C5C_ENABLE_PROTO_C5P
      c5p_(radio, transport, arbiter, &sys)
#if C5C_ENABLE_PROTO_MARAUDER
      ,
#endif
#endif
#if C5C_ENABLE_PROTO_MARAUDER
      marauder_(radio, transport, sys, arbiter)
#endif
{
  (void)radio;
  (void)transport;
  (void)sys;
  (void)arbiter;
  (void)settings;
}

void ProtocolBundle::registerAll(ProtocolRegistry& registry) {
#if C5C_ENABLE_PROTO_QM
  registry.registerAdapter(&qm_);
#endif
#if C5C_ENABLE_PROTO_C5P
  registry.registerAdapter(&c5p_);
#endif
#if C5C_ENABLE_PROTO_EVIL
  registry.registerAdapter(&evil_);
#endif
#if C5C_ENABLE_PROTO_PORKCHOP
  registry.registerAdapter(&porkchop_);
#endif
#if C5C_ENABLE_PROTO_MARAUDER
  registry.registerAdapter(&marauder_);
#endif
  (void)registry;
}

void ProtocolBundle::resetAll() {
#if C5C_ENABLE_PROTO_EVIL
  evil_.reset();
#endif
#if C5C_ENABLE_PROTO_QM
  qm_.reset();
#endif
#if C5C_ENABLE_PROTO_PORKCHOP
  porkchop_.reset();
#endif
#if C5C_ENABLE_PROTO_C5P
  c5p_.reset();
#endif
#if C5C_ENABLE_PROTO_MARAUDER
  marauder_.reset();
#endif
}

void ProtocolBundle::emitBootBannerUsb() {
#if C5C_ENABLE_PROTO_EVIL
  evil_.emitBootBannerUsb();
#endif
}

IProtocolAdapter* ProtocolBundle::adapterById(ProtocolId id) {
  switch (id) {
#if C5C_ENABLE_PROTO_EVIL
    case ProtocolId::EvilUart:      return &evil_;
#endif
#if C5C_ENABLE_PROTO_QM
    case ProtocolId::Quartermaster: return &qm_;
#endif
#if C5C_ENABLE_PROTO_PORKCHOP
    case ProtocolId::Porkchop:      return &porkchop_;
#endif
#if C5C_ENABLE_PROTO_C5P
    case ProtocolId::C5Plus:        return &c5p_;
#endif
#if C5C_ENABLE_PROTO_MARAUDER
    case ProtocolId::MarauderLite:  return &marauder_;
#endif
    default:
      return nullptr;
  }
}

const IProtocolAdapter* ProtocolBundle::adapterById(ProtocolId id) const {
  return const_cast<ProtocolBundle*>(this)->adapterById(id);
}

}  // namespace c5c
