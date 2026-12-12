#include <Moss/Moss_stdinc.h>

#include <atomic>
#include <cstdint>
#include <thread>

// Include your header file here, e.g.:
// #include "moss_atomic.h"

// Platform-specific CPU yield/pause for spinlock efficiency
#if defined(_MSC_VER)
    #include <intrin.h>
    #define MOSS_CPU_PAUSE() _mm_pause()
#elif defined(__x86_64__) || defined(__i386__)
    #include <immintrin.h>
    #define MOSS_CPU_PAUSE() _mm_pause()
#elif defined(__aarch64__) || defined(__arm__)
    #define MOSS_CPU_PAUSE() __asm__ __volatile__("yield" ::: "memory")
#else
    #define MOSS_CPU_PAUSE() std::this_thread::yield()
#endif

// ============================================================================
// Spinlocks
// ============================================================================

bool Moss_TryLockSpinlock(Moss_SpinLock *lock) {
    // Assumes Moss_SpinLock contains `int value;` or `uint32_t value;` (0 = unlocked, 1 = locked)
    std::atomic_ref<decltype(lock->value)> ref(lock->value);
    return ref.exchange(1, std::memory_order_acquire) == 0;
}

void Moss_LockSpinlock(Moss_SpinLock *lock) {
    std::atomic_ref<decltype(lock->value)> ref(lock->value);
    while (true) {
        // Attempt to acquire the lock
        if (ref.exchange(1, std::memory_order_acquire) == 0) {
            return;
        }
        // Spin using relaxed loads to avoid cache-line bouncing while waiting
        while (ref.load(std::memory_order_relaxed) != 0) {
            MOSS_CPU_PAUSE();
        }
    }
}

void Moss_UnlockSpinlock(Moss_SpinLock *lock) {
    std::atomic_ref<decltype(lock->value)> ref(lock->value);
    ref.store(0, std::memory_order_release);
}

// ============================================================================
// 32-bit Signed Int
// ============================================================================

int Moss_GetAtomicInt(Moss_AtomicInt *a) {
    return std::atomic_ref<int>(a->value).load(std::memory_order_seq_cst);
}

int Moss_SetAtomicInt(Moss_AtomicInt *a, int v) {
    return std::atomic_ref<int>(a->value).exchange(v, std::memory_order_seq_cst);
}

int Moss_AddAtomicInt(Moss_AtomicInt *a, int v) {
    // Returns the previous value (standard fetch_add behavior, matching SDL_AtomicAdd)
    return std::atomic_ref<int>(a->value).fetch_add(v, std::memory_order_seq_cst);
}

bool Moss_CompareAndSwapAtomicInt(Moss_AtomicInt *a, int oldval, int newval) {
    return std::atomic_ref<int>(a->value).compare_exchange_strong(oldval, newval, std::memory_order_seq_cst, std::memory_order_seq_cst);
}

// ============================================================================
// 32-bit Unsigned Int (Flags & Counters)
// ============================================================================

uint32_t Moss_GetAtomicU32(Moss_AtomicU32 *a) { return std::atomic_ref<uint32_t>(a->value).load(std::memory_order_seq_cst); }

uint32_t Moss_SetAtomicU32(Moss_AtomicU32 *a, uint32_t v) {
    return std::atomic_ref<uint32_t>(a->value).exchange(v, std::memory_order_seq_cst);
}

uint32_t Moss_AddAtomicU32(Moss_AtomicU32 *a, int32_t v) {
    // Cast signed delta to uint32_t for well-defined two's complement wrap-around
    return std::atomic_ref<uint32_t>(a->value).fetch_add(static_cast<uint32_t>(v), std::memory_order_seq_cst);
}

uint32_t Moss_AndAtomicU32(Moss_AtomicU32 *a, uint32_t v) {
    return std::atomic_ref<uint32_t>(a->value).fetch_and(v, std::memory_order_seq_cst);
}

uint32_t Moss_OrAtomicU32(Moss_AtomicU32 *a, uint32_t v) {
    return std::atomic_ref<uint32_t>(a->value).fetch_or(v, std::memory_order_seq_cst);
}

uint32_t Moss_XorAtomicU32(Moss_AtomicU32 *a, uint32_t v) {
    return std::atomic_ref<uint32_t>(a->value).fetch_xor(v, std::memory_order_seq_cst);
}

bool Moss_CompareAndSwapAtomicU32(Moss_AtomicU32 *a, uint32_t oldval, uint32_t newval) {
    return std::atomic_ref<uint32_t>(a->value).compare_exchange_strong(oldval, newval, std::memory_order_seq_cst, std::memory_order_seq_cst);
}

// ============================================================================
// 64-bit Unsigned Int (Timers, Ring Buffers, ABA Tags)
// ============================================================================

uint64_t Moss_GetAtomicU64(Moss_AtomicU64 *a) {
    return std::atomic_ref<uint64_t>(a->value).load(std::memory_order_seq_cst);
}

uint64_t Moss_SetAtomicU64(Moss_AtomicU64 *a, uint64_t v) {
    return std::atomic_ref<uint64_t>(a->value).exchange(v, std::memory_order_seq_cst);
}

uint64_t Moss_AddAtomicU64(Moss_AtomicU64 *a, int64_t v) {
    return std::atomic_ref<uint64_t>(a->value).fetch_add(static_cast<uint64_t>(v), std::memory_order_seq_cst);
}

uint64_t Moss_AndAtomicU64(Moss_AtomicU64 *a, uint64_t v) {
    return std::atomic_ref<uint64_t>(a->value).fetch_and(v, std::memory_order_seq_cst);
}

uint64_t Moss_OrAtomicU64(Moss_AtomicU64 *a, uint64_t v) {
    return std::atomic_ref<uint64_t>(a->value).fetch_or(v, std::memory_order_seq_cst);
}

uint64_t Moss_XorAtomicU64(Moss_AtomicU64 *a, uint64_t v) {
    return std::atomic_ref<uint64_t>(a->value).fetch_xor(v, std::memory_order_seq_cst);
}

bool Moss_CompareAndSwapAtomicU64(Moss_AtomicU64 *a, uint64_t oldval, uint64_t newval) {
    return std::atomic_ref<uint64_t>(a->value).compare_exchange_strong(oldval, newval, std::memory_order_seq_cst, std::memory_order_seq_cst);
}

// ============================================================================
// Pointers
// ============================================================================

void *Moss_GetAtomicPointer(void * volatile *a) {
    void **ptr = const_cast<void **>(a);
    return std::atomic_ref<void *>(*ptr).load(std::memory_order_seq_cst);
}

void *Moss_SetAtomicPointer(void * volatile *a, void *v) {
    void **ptr = const_cast<void **>(a);
    return std::atomic_ref<void *>(*ptr).exchange(v, std::memory_order_seq_cst);
}

bool Moss_CompareAndSwapAtomicPointer(void * volatile *a, void *oldval, void *newval) {
    void **ptr = const_cast<void **>(a);
    return std::atomic_ref<void *>(*ptr).compare_exchange_strong(
        oldval, newval, std::memory_order_seq_cst, std::memory_order_seq_cst
    );
}