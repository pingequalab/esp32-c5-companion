#include "radio_arbiter.h"

namespace c5c {

RadioArbiter::RadioArbiter()
    : owner_(ProtocolId::None), priority_(RadioPriority::None) {}

void RadioArbiter::reset() {
  owner_ = ProtocolId::None;
  priority_ = RadioPriority::None;
}

bool RadioArbiter::acquire(ProtocolId owner, RadioPriority prio) {
  if (owner == ProtocolId::None || prio == RadioPriority::None) {
    return false;
  }
  if (priority_ == RadioPriority::None) {
    owner_ = owner;
    priority_ = prio;
    return true;
  }
  if (owner_ == owner) {
    if (static_cast<uint8_t>(prio) > static_cast<uint8_t>(priority_)) {
      priority_ = prio;
    }
    return true;
  }
  if (static_cast<uint8_t>(prio) > static_cast<uint8_t>(priority_)) {
    owner_ = owner;
    priority_ = prio;
    return true;
  }
  return false;
}

void RadioArbiter::release(ProtocolId owner) {
  if (owner_ == owner) {
    owner_ = ProtocolId::None;
    priority_ = RadioPriority::None;
  }
}

void RadioArbiter::restorePriority(ProtocolId owner, RadioPriority prev_prio) {
  if (owner_ != owner) return;
  if (static_cast<uint8_t>(prev_prio) > static_cast<uint8_t>(priority_)) {
    return;
  }
  if (prev_prio == RadioPriority::None) {
    owner_ = ProtocolId::None;
    priority_ = RadioPriority::None;
  } else {
    priority_ = prev_prio;
  }
}

void RadioArbiter::forceRelease() {
  reset();
}

bool RadioArbiter::canRunBackground() const {
  return static_cast<uint8_t>(priority_) <= static_cast<uint8_t>(RadioPriority::Background);
}

ScopedRadioLease::ScopedRadioLease(RadioArbiter& arbiter,
                                   ProtocolId owner,
                                   RadioPriority prio)
    : arbiter_(arbiter),
      owner_(owner),
      prio_(prio),
      prev_prio_(RadioPriority::None),
      granted_(false),
      owns_release_(false) {
  if (owner == ProtocolId::None || prio == RadioPriority::None) {
    return;
  }
  const bool same_owner = (arbiter_.currentOwner() == owner);
  const RadioPriority cur_prio = arbiter_.currentPriority();
  // Preserve existing equal/higher-priority lease already held by same owner without taking release ownership
  if (same_owner &&
      static_cast<uint8_t>(cur_prio) >= static_cast<uint8_t>(prio)) {
    granted_ = true;
    owns_release_ = false;
    return;
  }
  if (same_owner) {
    prev_prio_ = cur_prio;
  }
  if (arbiter_.acquire(owner, prio)) {
    granted_ = true;
    owns_release_ = true;
  } else {
    prev_prio_ = RadioPriority::None;
  }
}

ScopedRadioLease::~ScopedRadioLease() {
  if (owns_release_ &&
      arbiter_.currentOwner() == owner_ &&
      arbiter_.currentPriority() == prio_) {
    arbiter_.restorePriority(owner_, prev_prio_);
  }
}

}  // namespace c5c
