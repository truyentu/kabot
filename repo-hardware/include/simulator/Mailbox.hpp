#pragma once
#include <atomic>
#include <type_traits>

namespace simulator {
// Single producer, single consumer. A successful read transfers ownership back.
// Payload copying is protected by exclusive ownership, not a racy seqlock.
template<class T> struct alignas(64) Mailbox {
 static_assert(std::is_trivially_copyable_v<T>);
 static_assert(std::atomic<unsigned>::is_always_lock_free);
 alignas(64) std::atomic<unsigned> full{0};
 alignas(64) T payload{};
 bool TryWrite(const T& value) noexcept {
  if(full.load(std::memory_order_acquire)!=0) return false;
  payload=value;
  full.store(1,std::memory_order_release); return true;
 }
 bool TryRead(T& value) noexcept {
  if(full.load(std::memory_order_acquire)!=1) return false;
  value=payload;
  full.store(0,std::memory_order_release); return true;
 }
};
} // namespace simulator
