#include <Moss/Moss_stdinc.h>

// ============================================================================
// Spinlocks
// ============================================================================

bool Moss_TryLockSpinlock(Moss_SpinLock *lock) {
#if defined(MOSS_COMPILER_MSVC)
    return _InterlockedExchange(reinterpret_cast<volatile long *>(lock), 1L) == 0L;
#else
    return __atomic_exchange_n(lock, 1, __ATOMIC_ACQUIRE) == 0;
#endif
}

void Moss_LockSpinlock(Moss_SpinLock *lock) {
    while (true) {
        if (Moss_TryLockSpinlock(lock)) {
            return;
        }
#if defined(MOSS_COMPILER_MSVC)
        while (*static_cast<volatile const int *>(lock) != 0) {
            MOSS_CPU_PAUSE();
        }
#else
        while (__atomic_load_n(lock, __ATOMIC_RELAXED) != 0) {
            MOSS_CPU_PAUSE();
        }
#endif
    }
}

void Moss_UnlockSpinlock(Moss_SpinLock *lock) {
#if defined(MOSS_COMPILER_MSVC)
    _ReadWriteBarrier();
    *static_cast<volatile int *>(lock) = 0;
#else
    __atomic_store_n(lock, 0, __ATOMIC_RELEASE);
#endif
}

// ============================================================================
// 32-bit Signed Int
// ============================================================================

int Moss_GetAtomicInt(Moss_AtomicInt *a) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<int>(_InterlockedOr(reinterpret_cast<volatile long *>(&a->value), 0L));
#else
    return __atomic_load_n(&a->value, __ATOMIC_SEQ_CST);
#endif
}

int Moss_SetAtomicInt(Moss_AtomicInt *a, int v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<int>(_InterlockedExchange(reinterpret_cast<volatile long *>(&a->value), static_cast<long>(v)));
#else
    return __atomic_exchange_n(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

int Moss_AddAtomicInt(Moss_AtomicInt *a, int v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<int>(_InterlockedExchangeAdd(reinterpret_cast<volatile long *>(&a->value), static_cast<long>(v)));
#else
    return __atomic_fetch_add(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

bool Moss_CompareAndSwapAtomicInt(Moss_AtomicInt *a, int oldval, int newval) {
#if defined(MOSS_COMPILER_MSVC)
    return _InterlockedCompareExchange(
        reinterpret_cast<volatile long *>(&a->value),
        static_cast<long>(newval),
        static_cast<long>(oldval)
    ) == static_cast<long>(oldval);
#else
    return __atomic_compare_exchange_n(&a->value, &oldval, newval, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
#endif
}

// ============================================================================
// 32-bit Unsigned Int (Flags & Counters)
// ============================================================================

uint32_t Moss_GetAtomicU32(Moss_AtomicU32 *a) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint32_t>(_InterlockedOr(reinterpret_cast<volatile long *>(&a->value), 0L));
#else
    return __atomic_load_n(&a->value, __ATOMIC_SEQ_CST);
#endif
}

uint32_t Moss_SetAtomicU32(Moss_AtomicU32 *a, uint32_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint32_t>(_InterlockedExchange(reinterpret_cast<volatile long *>(&a->value), static_cast<long>(v)));
#else
    return __atomic_exchange_n(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

uint32_t Moss_AddAtomicU32(Moss_AtomicU32 *a, int32_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint32_t>(_InterlockedExchangeAdd(reinterpret_cast<volatile long *>(&a->value), static_cast<long>(v)));
#else
    return __atomic_fetch_add(&a->value, static_cast<uint32_t>(v), __ATOMIC_SEQ_CST);
#endif
}

uint32_t Moss_AndAtomicU32(Moss_AtomicU32 *a, uint32_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint32_t>(_InterlockedAnd(reinterpret_cast<volatile long *>(&a->value), static_cast<long>(v)));
#else
    return __atomic_fetch_and(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

uint32_t Moss_OrAtomicU32(Moss_AtomicU32 *a, uint32_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint32_t>(_InterlockedOr(reinterpret_cast<volatile long *>(&a->value), static_cast<long>(v)));
#else
    return __atomic_fetch_or(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

uint32_t Moss_XorAtomicU32(Moss_AtomicU32 *a, uint32_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint32_t>(_InterlockedXor(reinterpret_cast<volatile long *>(&a->value), static_cast<long>(v)));
#else
    return __atomic_fetch_xor(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

bool Moss_CompareAndSwapAtomicU32(Moss_AtomicU32 *a, uint32_t oldval, uint32_t newval) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint32_t>(_InterlockedCompareExchange(
        reinterpret_cast<volatile long *>(&a->value),
        static_cast<long>(newval),
        static_cast<long>(oldval)
    )) == oldval;
#else
    return __atomic_compare_exchange_n(&a->value, &oldval, newval, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
#endif
}

// ============================================================================
// 64-bit Unsigned Int (Timers, Ring Buffers, ABA Tags)
// ============================================================================

uint64_t Moss_GetAtomicU64(Moss_AtomicU64 *a) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint64_t>(_InterlockedOr64(reinterpret_cast<volatile long long *>(&a->value), 0LL));
#else
    return __atomic_load_n(&a->value, __ATOMIC_SEQ_CST);
#endif
}

uint64_t Moss_SetAtomicU64(Moss_AtomicU64 *a, uint64_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint64_t>(_InterlockedExchange64(reinterpret_cast<volatile long long *>(&a->value), static_cast<long long>(v)));
#else
    return __atomic_exchange_n(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

uint64_t Moss_AddAtomicU64(Moss_AtomicU64 *a, int64_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint64_t>(_InterlockedExchangeAdd64(reinterpret_cast<volatile long long *>(&a->value), static_cast<long long>(v)));
#else
    return __atomic_fetch_add(&a->value, static_cast<uint64_t>(v), __ATOMIC_SEQ_CST);
#endif
}

uint64_t Moss_AndAtomicU64(Moss_AtomicU64 *a, uint64_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint64_t>(_InterlockedAnd64(reinterpret_cast<volatile long long *>(&a->value), static_cast<long long>(v)));
#else
    return __atomic_fetch_and(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

uint64_t Moss_OrAtomicU64(Moss_AtomicU64 *a, uint64_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint64_t>(_InterlockedOr64(reinterpret_cast<volatile long long *>(&a->value), static_cast<long long>(v)));
#else
    return __atomic_fetch_or(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

uint64_t Moss_XorAtomicU64(Moss_AtomicU64 *a, uint64_t v) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint64_t>(_InterlockedXor64(reinterpret_cast<volatile long long *>(&a->value), static_cast<long long>(v)));
#else
    return __atomic_fetch_xor(&a->value, v, __ATOMIC_SEQ_CST);
#endif
}

bool Moss_CompareAndSwapAtomicU64(Moss_AtomicU64 *a, uint64_t oldval, uint64_t newval) {
#if defined(MOSS_COMPILER_MSVC)
    return static_cast<uint64_t>(_InterlockedCompareExchange64(
        reinterpret_cast<volatile long long *>(&a->value),
        static_cast<long long>(newval),
        static_cast<long long>(oldval)
    )) == oldval;
#else
    return __atomic_compare_exchange_n(&a->value, &oldval, newval, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
#endif
}

// ============================================================================
// Pointers
// ============================================================================

void *Moss_GetAtomicPointer(void * volatile *a) {
#if defined(MOSS_COMPILER_MSVC)
    return _InterlockedCompareExchangePointer(a, nullptr, nullptr);
#else
    return __atomic_load_n(a, __ATOMIC_SEQ_CST);
#endif
}

void *Moss_SetAtomicPointer(void * volatile *a, void *v) {
#if defined(MOSS_COMPILER_MSVC)
    return _InterlockedExchangePointer(a, v);
#else
    return __atomic_exchange_n(a, v, __ATOMIC_SEQ_CST);
#endif
}

bool Moss_CompareAndSwapAtomicPointer(void * volatile *a, void *oldval, void *newval) {
#if defined(MOSS_COMPILER_MSVC)
    return _InterlockedCompareExchangePointer(a, newval, oldval) == oldval;
#else
    return __atomic_compare_exchange_n(a, &oldval, newval, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
#endif
}