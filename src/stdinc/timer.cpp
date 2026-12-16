#include <Moss/Moss_stdinc.h>


#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <queue>
#include <thread>
#include <unordered_set>
#include <vector>

#if defined(MOSS_PLATFORM_WINDOWS)
    #define WIN32_LEAN_AND_MEAN
    #include <windows.h>
    #include <timeapi.h>
    #pragma comment(lib, "winmm.lib")
#elif defined(__x86_64__) || defined(__i386__)
    #include <immintrin.h>
#endif

// Include your header file here, e.g.:
// #include "moss_timer.h"

namespace {

using SteadyClock = std::chrono::steady_clock;

// Anchor point so GetTicksMS/NS starts near 0 at engine startup
const SteadyClock::time_point g_StartEpoch = SteadyClock::now();

inline void CpuRelax() {
#if defined(_MSC_VER)
    _mm_pause();
#elif defined(__x86_64__) || defined(__i386__)
    _mm_pause();
#elif defined(__aarch64__) || defined(__arm__)
    __asm__ __volatile__("yield" ::: "memory");
#else
    std::this_thread::yield();
#endif
}

// ============================================================================
// Internal Callback Timer Scheduler (Single worker thread + min-heap)
// ============================================================================

struct TimerEntry {
    Moss_TimerID id;
    SteadyClock::time_point nextFire;
    bool isNanosecond;
    uint64_t interval; // ms or ns depending on isNanosecond
    Moss_TimerCallback cbMS;
    Moss_NSTimerCallback cbNS;
    void* userdata;

    // Min-heap comparator (earliest fire time at top)
    bool operator>(const TimerEntry& other) const {
        return nextFire > other.nextFire;
    }
};

class CallbackTimerManager {
public:
    static CallbackTimerManager& Instance() {
        static CallbackTimerManager instance;
        return instance;
    }

    Moss_TimerID AddTimer(uint64_t interval, bool isNS, Moss_TimerCallback cbMS, Moss_NSTimerCallback cbNS, void* userdata) {
        if ((!isNS && !cbMS) || (isNS && !cbNS)) {
            return 0;
        }

        Moss_TimerID id = m_nextId.fetch_add(1, std::memory_order_relaxed);
        if (id == 0) {
            id = m_nextId.fetch_add(1, std::memory_order_relaxed);
        }

        auto now = SteadyClock::now();
        auto fireTime = isNS ? now + std::chrono::nanoseconds(interval) : now + std::chrono::milliseconds(interval); {
            std::lock_guard<std::mutex> lock(m_mutex);
            EnsureThreadStarted();
            m_activeIds.insert(id);
            m_queue.push(TimerEntry{id, fireTime, isNS, interval, cbMS, cbNS, userdata});
        }
        m_cv.notify_one();
        return id;
    }

    bool RemoveTimer(Moss_TimerID id) {
        if (id == 0) {
            return false;
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_activeIds.erase(id) > 0;
    }

    ~CallbackTimerManager() {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_shutdown = true;
        }
        m_cv.notify_all();
        if (m_worker.joinable()) {
            m_worker.join();
        }
    }

private:
    CallbackTimerManager() = default;

    void EnsureThreadStarted() {
        if (!m_started) {
            m_started = true;
            m_worker = std::thread(&CallbackTimerManager::WorkerLoop, this);
        }
    }

    void WorkerLoop() {
        std::unique_lock<std::mutex> lock(m_mutex);
        while (!m_shutdown) {
            if (m_queue.empty()) {
                m_cv.wait(lock, [this] { return m_shutdown || !m_queue.empty(); });
                continue;
            }

            auto now = SteadyClock::now();
            const TimerEntry& top = m_queue.top();

            if (top.nextFire > now) {
                m_cv.wait_until(lock, top.nextFire);
                continue;
            }

            TimerEntry current = top;
            m_queue.pop();

            // Skip if removed before firing
            if (m_activeIds.find(current.id) == m_activeIds.end()) {
                continue;
            }

            // Unlock while invoking user callback so timers can be added/removed inside callbacks
            lock.unlock();
            uint64_t nextInterval = current.isNanosecond
                ? current.cbNS(current.userdata, current.id, current.interval)
                : static_cast<uint64_t>(current.cbMS(current.userdata, current.id, static_cast<uint32_t>(current.interval)));
            lock.lock();

            if (m_shutdown) {
                break;
            }

            // Reschedule if callback returned a non-zero interval and wasn't removed during execution
            if (nextInterval > 0 && m_activeIds.find(current.id) != m_activeIds.end()) {
                current.interval = nextInterval;
                current.nextFire = current.isNanosecond
                    ? SteadyClock::now() + std::chrono::nanoseconds(nextInterval)
                    : SteadyClock::now() + std::chrono::milliseconds(nextInterval);
                m_queue.push(current);
            } else {
                m_activeIds.erase(current.id);
            }
        }
    }

    std::mutex m_mutex;
    std::condition_variable m_cv;
    std::priority_queue<TimerEntry, std::vector<TimerEntry>, std::greater<TimerEntry>> m_queue;
    std::unordered_set<Moss_TimerID> m_activeIds;
    std::atomic<Moss_TimerID> m_nextId{1};
    std::thread m_worker;
    bool m_started = false;
    bool m_shutdown = false;
};

} // namespace

// ============================================================================
// High-resolution monotonic clock
// ============================================================================

uint64_t Moss_GetTicksNS(void) {
    auto now = SteadyClock::now();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(now - g_StartEpoch).count()
    );
}

uint64_t Moss_GetTicksMS(void) {
    return Moss_GetTicksNS() / 1000000ULL;
}

uint64_t Moss_GetPerformanceCounter(void) {
#if defined(MOSS_PLATFORM_WINDOWS)
    LARGE_INTEGER counter;
    QueryPerformanceCounter(&counter);
    return static_cast<uint64_t>(counter.QuadPart);
#else
    return Moss_GetTicksNS();
#endif
}

uint64_t Moss_GetPerformanceFrequency(void) {
#if defined(MOSS_PLATFORM_WINDOWS)
    LARGE_INTEGER freq;
    QueryPerformanceFrequency(&freq);
    return static_cast<uint64_t>(freq.QuadPart);
#else
    return 1000000000ULL; // 1 GHz (nanosecond resolution)
#endif
}

// ============================================================================
// Delta-time helpers
// ============================================================================

float Moss_GetElapsedSeconds(uint64_t startCounter) {
    uint64_t now = Moss_GetPerformanceCounter();
    uint64_t freq = Moss_GetPerformanceFrequency();
    if (now <= startCounter || freq == 0) {
        return 0.0f;
    }
    return static_cast<float>(static_cast<double>(now - startCounter) / static_cast<double>(freq));
}

float Moss_GetElapsedMilliseconds(uint64_t startCounter) {
    return Moss_GetElapsedSeconds(startCounter) * 1000.0f;
}

float Moss_GetMillisecondsAndReset(uint64_t* counter) {
    if (!counter) {
        return 0.0f;
    }
    uint64_t now = Moss_GetPerformanceCounter();
    uint64_t prev = *counter;
    *counter = now;

    uint64_t freq = Moss_GetPerformanceFrequency();
    if (now <= prev || freq == 0) {
        return 0.0f;
    }
    return static_cast<float>(static_cast<double>(now - prev) * 1000.0 / static_cast<double>(freq));
}

// ============================================================================
// Sleeping & Yielding
// ============================================================================

void Moss_Yield(void) {
    std::this_thread::yield();
}

void Moss_DelayMS(uint32_t ms) {
    if (ms == 0) {
        Moss_Yield();
        return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

void Moss_DelayNS(uint64_t ns) {
    if (ns == 0) {
        Moss_Yield();
        return;
    }
    std::this_thread::sleep_for(std::chrono::nanoseconds(ns));
}

void Moss_DelayPreciseNS(uint64_t ns) {
    if (ns == 0) {
        return;
    }

    auto start = SteadyClock::now();
    auto target = start + std::chrono::nanoseconds(ns);

    // Coarse sleep until ~1.5ms remain to avoid OS scheduler overshoots
    constexpr auto SPIN_THRESHOLD = std::chrono::microseconds(1500);
    if (std::chrono::nanoseconds(ns) > SPIN_THRESHOLD) {
#if defined(MOSS_PLATFORM_WINDOWS)
        // Request 1ms Windows timer resolution during the coarse sleep
        timeBeginPeriod(1);
#endif
        std::this_thread::sleep_until(target - SPIN_THRESHOLD);
#if defined(MOSS_PLATFORM_WINDOWS)
        timeEndPeriod(1);
#endif
    }

    // Spin-wait the remaining tail for sub-microsecond frame pacing
    while (SteadyClock::now() < target) { CpuRelax(); }
}

// ============================================================================
// Callback Timers
// ============================================================================
Moss_TimerID Moss_AddTimerMS(uint32_t intervalMS, Moss_TimerCallback callback, void* userdata) { return CallbackTimerManager::Instance().AddTimer(intervalMS, false, callback, nullptr, userdata); }
Moss_TimerID Moss_AddTimerNS(uint64_t intervalNS, Moss_NSTimerCallback callback, void* userdata) { return CallbackTimerManager::Instance().AddTimer(intervalNS, true, nullptr, callback, userdata); }

bool Moss_RemoveTimer(Moss_TimerID id) { return CallbackTimerManager::Instance().RemoveTimer(id); }

