#include "protocol_registry.h"

#include <string.h>

namespace c5c {

ProtocolRegistry::ProtocolRegistry() : count_(0) {
  clear();
}

void ProtocolRegistry::clear() {
  for (size_t i = 0; i < kC5cMaxProtocols; ++i) {
    slots_[i] = nullptr;
  }
  count_ = 0;
}

bool ProtocolRegistry::isEnabled(const ProtocolDescriptor& desc,
                                 uint32_t disabled_proto_mask) {
  if (desc.enable_bit >= 32U) {
    return true;
  }
  return (disabled_proto_mask & (1UL << desc.enable_bit)) == 0UL;
}

bool ProtocolRegistry::registerAdapter(IProtocolAdapter* adapter) {
  if (!adapter || count_ >= kC5cMaxProtocols) {
    return false;
  }
  const ProtocolDescriptor& desc = adapter->descriptor();
  if (desc.id == ProtocolId::None ||
      !desc.slug || desc.slug[0] == '\0' ||
      desc.enable_bit >= 32U) {
    return false;
  }
  for (size_t i = 0; i < count_; ++i) {
    const ProtocolDescriptor& existing = slots_[i]->descriptor();
    if (existing.id == desc.id ||
        existing.enable_bit == desc.enable_bit ||
        strcmp(existing.slug, desc.slug) == 0) {
      return false;
    }
  }

  // Insert sorted by ascending priority (stable among equal priorities)
  size_t insert_at = count_;
  while (insert_at > 0 && slots_[insert_at - 1]->descriptor().priority > desc.priority) {
    slots_[insert_at] = slots_[insert_at - 1];
    insert_at--;
  }
  slots_[insert_at] = adapter;
  count_++;
  return true;
}

IProtocolAdapter* ProtocolRegistry::at(size_t index) const {
  return (index < count_) ? slots_[index] : nullptr;
}

IProtocolAdapter* ProtocolRegistry::findById(ProtocolId id) const {
  if (id == ProtocolId::None) return nullptr;
  for (size_t i = 0; i < count_; ++i) {
    if (slots_[i]->descriptor().id == id) {
      return slots_[i];
    }
  }
  return nullptr;
}

IProtocolAdapter* ProtocolRegistry::findMatch(const char* line,
                                              size_t len,
                                              ProtocolId active_session_id,
                                              PortId port,
                                              uint32_t disabled_proto_mask,
                                              MatchResult* out_match) const {
  if (out_match) *out_match = MatchResult::NoMatch;
  if (!line || len == 0 || len >= kC5cMaxLineBytes) {
    return nullptr;
  }
  for (size_t i = 0; i < count_; ++i) {
    IProtocolAdapter* adapter = slots_[i];
    const ProtocolDescriptor& desc = adapter->descriptor();
    if (!isEnabled(desc, disabled_proto_mask)) {
      continue;
    }
    const bool is_active = (desc.id == active_session_id);
    const MatchResult res = adapter->matchLine(line, len, is_active, port);
    if (res != MatchResult::NoMatch) {
      if (out_match) *out_match = res;
      return adapter;
    }
  }
  return nullptr;
}

size_t ProtocolRegistry::countMatches(const char* line,
                                      size_t len,
                                      ProtocolId active_session_id,
                                      PortId port,
                                      uint32_t disabled_proto_mask) const {
  if (!line || len == 0 || len >= kC5cMaxLineBytes) {
    return 0;
  }
  size_t hits = 0;
  for (size_t i = 0; i < count_; ++i) {
    IProtocolAdapter* adapter = slots_[i];
    const ProtocolDescriptor& desc = adapter->descriptor();
    if (!isEnabled(desc, disabled_proto_mask)) {
      continue;
    }
    const bool is_active = (desc.id == active_session_id);
    if (adapter->matchLine(line, len, is_active, port) != MatchResult::NoMatch) {
      hits++;
    }
  }
  return hits;
}

}  // namespace c5c
