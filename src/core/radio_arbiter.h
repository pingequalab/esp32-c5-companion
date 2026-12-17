#pragma once

#include "c5c_types.h"

namespace c5c {

// Three-tier radio ownership arbiter:
//   ForegroundSession (3) > OneShotScan (2) > Background (1) > None (0).
class RadioArbiter {
 public:
  RadioArbiter();

  void reset();

  // Attempt to acquire radio ownership:
  //   - Succeeds when idle.
  //   - Same owner always succeeds (upgrades priority when prio > current, preserves higher priority otherwise).
  //   - Different owner requires STRICTLY higher priority (> current priority).
  bool acquire(ProtocolId owner, RadioPriority prio);

  // Restore a same-owner lease back to a previous lower priority (or release if None).
  void restorePriority(ProtocolId owner, RadioPriority prev_prio);

  // Release ownership only if currently held by `owner`.
  void release(ProtocolId owner);

  // Force-clear regardless of owner (used on engine reset / session teardown).
  void forceRelease();

  bool canRunBackground() const;
  bool isBusy() const { return priority_ != RadioPriority::None; }
  ProtocolId currentOwner() const { return owner_; }
  RadioPriority currentPriority() const { return priority_; }

 private:
  ProtocolId    owner_;
  RadioPriority priority_;
};

// RAII guard for one-shot scans; safe under re-entrant higher-priority leases.
class ScopedRadioLease {
 public:
  ScopedRadioLease(RadioArbiter& arbiter, ProtocolId owner, RadioPriority prio);
  ~ScopedRadioLease();

  ScopedRadioLease(const ScopedRadioLease&) = delete;
  ScopedRadioLease& operator=(const ScopedRadioLease&) = delete;

  // True if caller is permitted to use the radio (newly acquired OR already held by same owner).
  bool granted() const { return granted_; }
  // True only when this RAII instance actually acquired a new lease and will release on exit.
  bool ownsRelease() const { return owns_release_; }

 private:
  RadioArbiter& arbiter_;
  ProtocolId    owner_;
  RadioPriority prio_;
  RadioPriority prev_prio_;
  bool          granted_;
  bool          owns_release_;
};

}  // namespace c5c
