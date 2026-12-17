#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace c5c {

// Zero-heap lock-free Single-Producer / Single-Consumer (SPSC) ring buffer for
// 802.11 promiscuous management frames.
//
// Concurrency contract:
//   - Exactly one producer (ESP-IDF Wi-Fi driver task RX callback) calls tryPush().
//   - Exactly one consumer (Arduino loopTask / CompanionEngine::tick) calls
//     peek(), consume(), and drainDiscard().
//   - drainDiscard() advances ONLY read_idx_ (never mutates write_idx_), preserving
//     strict SPSC ownership even if a trailing callback races with promiscuous disable.
template <size_t Capacity = 32U, size_t MaxPayloadBytes = 256U>
class PromiscuousRing {
  static_assert(Capacity >= 2U && ((Capacity & (Capacity - 1U)) == 0U),
                "PromiscuousRing Capacity must be a power of two >= 2");
  static_assert(MaxPayloadBytes >= 36U && MaxPayloadBytes <= 1024U,
                "PromiscuousRing MaxPayloadBytes must be in [36, 1024]");

 public:
  static constexpr size_t   kCapacity        = Capacity;
  static constexpr size_t   kMaxPayloadBytes = MaxPayloadBytes;
  static constexpr uint32_t kMask            = static_cast<uint32_t>(Capacity - 1U);

  struct Slot {
    uint8_t  type_subtype;
    uint8_t  channel;
    int8_t   rssi;
    uint8_t  truncated;
    uint16_t payload_len;
    uint32_t seen_ms;
    uint8_t  payload[MaxPayloadBytes];
  };

  PromiscuousRing()
      : write_idx_(0U),
        read_idx_(0U),
        rx_count_(0U),
        dropped_count_(0U) {}

  // Producer-only: push a frame snapshot (oversized frames retain their first MaxPayloadBytes).
  bool tryPush(uint8_t type_subtype,
               uint8_t channel,
               int8_t rssi,
               const uint8_t* payload,
               size_t payload_len,
               uint32_t seen_ms) {
    const uint32_t w = write_idx_.load(std::memory_order_relaxed);
    const uint32_t r = read_idx_.load(std::memory_order_acquire);
    if (static_cast<uint32_t>(w - r) >= static_cast<uint32_t>(Capacity)) {
      dropped_count_.fetch_add(1U, std::memory_order_relaxed);
      return false;
    }

    Slot& slot = slots_[w & kMask];
    slot.type_subtype = type_subtype;
    slot.channel = channel;
    slot.rssi = rssi;
    slot.seen_ms = seen_ms;

    size_t copy_len = 0U;
    bool trunc = false;
    if (payload && payload_len > 0U) {
      if (payload_len > MaxPayloadBytes) {
        copy_len = MaxPayloadBytes;
        trunc = true;
      } else {
        copy_len = payload_len;
      }
      memcpy(slot.payload, payload, copy_len);
    }
    slot.truncated = trunc ? 1U : 0U;
    slot.payload_len = static_cast<uint16_t>(copy_len);

    write_idx_.store(w + 1U, std::memory_order_release);
    rx_count_.fetch_add(1U, std::memory_order_relaxed);
    return true;
  }

  // Consumer-only: zero-copy borrow of oldest queued slot, or nullptr if empty.
  const Slot* peek() const {
    const uint32_t r = read_idx_.load(std::memory_order_relaxed);
    const uint32_t w = write_idx_.load(std::memory_order_acquire);
    if (r == w) {
      return nullptr;
    }
    return &slots_[r & kMask];
  }

  // Consumer-only: release the slot returned by peek().
  void consume() {
    const uint32_t r = read_idx_.load(std::memory_order_relaxed);
    const uint32_t w = write_idx_.load(std::memory_order_acquire);
    if (r != w) {
      read_idx_.store(r + 1U, std::memory_order_release);
    }
  }

  // Consumer-only: discard all currently queued frames without touching write_idx_.
  size_t drainDiscard() {
    const uint32_t r = read_idx_.load(std::memory_order_relaxed);
    const uint32_t w = write_idx_.load(std::memory_order_acquire);
    const uint32_t pending = static_cast<uint32_t>(w - r);
    if (pending > 0U) {
      read_idx_.store(w, std::memory_order_release);
    }
    return static_cast<size_t>(pending);
  }

  // Diagnostics (read read_idx_ before write_idx_ so concurrent consumer cannot underflow w - r)
  size_t size() const {
    const uint32_t r = read_idx_.load(std::memory_order_acquire);
    const uint32_t w = write_idx_.load(std::memory_order_acquire);
    return static_cast<size_t>(static_cast<uint32_t>(w - r));
  }

  uint32_t rxCount() const { return rx_count_.load(std::memory_order_relaxed); }
  uint32_t droppedCount() const { return dropped_count_.load(std::memory_order_relaxed); }

  // Init-time reset only (must NOT be called concurrently with producer)
  void resetUnsafe() {
    write_idx_.store(0U, std::memory_order_relaxed);
    read_idx_.store(0U, std::memory_order_relaxed);
    rx_count_.store(0U, std::memory_order_relaxed);
    dropped_count_.store(0U, std::memory_order_relaxed);
  }

 private:
  Slot                  slots_[Capacity];
  std::atomic<uint32_t> write_idx_;
  std::atomic<uint32_t> read_idx_;
  std::atomic<uint32_t> rx_count_;
  std::atomic<uint32_t> dropped_count_;
};

using DefaultPromiscuousRing = PromiscuousRing<32U, 256U>;
static_assert(sizeof(DefaultPromiscuousRing) <= 9600U,
              "DefaultPromiscuousRing static RAM footprint must stay <= 9.6 KB");

}  // namespace c5c
