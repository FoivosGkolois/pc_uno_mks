#pragma once
#include <cstddef>
#include <cstdint>

struct k_mutex {};
struct k_thread {};
using k_tid_t = k_thread*;
using k_thread_entry_t = void(*)(void*, void*, void*);

#define K_FOREVER (-1)
#define K_NO_WAIT 0
#define K_MUTEX_DEFINE(name) k_mutex name
#define K_THREAD_STACK_DEFINE(name, size) std::uint8_t name[size]
#define K_THREAD_STACK_SIZEOF(name) sizeof(name)

inline int k_mutex_lock(k_mutex*, int) { return 0; }
inline int k_mutex_unlock(k_mutex*) { return 0; }
inline k_tid_t k_thread_create(k_thread* thread, std::uint8_t*, std::size_t,
                               k_thread_entry_t, void*, void*, void*,
                               int, std::uint32_t, int) {
  return thread;
}
inline void k_usleep(std::uint32_t) {}
