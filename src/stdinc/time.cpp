#include <Moss/Moss_stdinc.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>

// Include your header file here, e.g.:
// #include "moss_time.h"

namespace {
constexpr int64_t NS_PER_SECOND = 1000000000LL;

bool IsLeapYear(int year) {  return (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0); }

// Thread-safe wrappers around gmtime and localtime
bool SafeGmTime(time_t t, std::tm* outTm) {
#if defined(MOSS_PLATFORM_WINDOWS)
    return gmtime_s(outTm, &t) == 0;
#else
    return gmtime_r(&t, outTm) != nullptr;
#endif
}

bool SafeLocalTime(time_t t, std::tm* outTm) {
#if defined(MOSS_PLATFORM_WINDOWS)
    return localtime_s(outTm, &t) == 0;
#else
    return localtime_r(&t, outTm) != nullptr;
#endif
}

// Howard Hinnant's civil-to-days algorithm (days since 1970-01-01)
int64_t DaysFromCivil(int y, unsigned m, unsigned d) {
    y -= m <= 2;
    const int era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return static_cast<int64_t>(era) * 146097 + static_cast<int64_t>(doe) - 719468;
}

} // namespace

// ============================================================================
// Wall-clock queries & conversions
// ============================================================================

bool Moss_GetCurrentTime(Moss_Time* ticks) {
    if (!ticks) {
        return false;
    }
    auto now = std::chrono::system_clock::now();
    auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
    *ticks = static_cast<Moss_Time>(ns);
    return true;
}

bool Moss_TimeToDateTime(Moss_Time ticks, Moss_DateTime* dt, bool localTime) {
    if (!dt) {
        return false;
    }

    // Euclidean division so negative timestamps (pre-1970) keep nanosecond in [0, 999999999]
    int64_t seconds = ticks / NS_PER_SECOND;
    int64_t nanosecond = ticks % NS_PER_SECOND;
    if (nanosecond < 0) {
        seconds -= 1;
        nanosecond += NS_PER_SECOND;
    }

    time_t rawTime = static_cast<time_t>(seconds);
    std::tm tmVal{};
    bool ok = localTime ? SafeLocalTime(rawTime, &tmVal) : SafeGmTime(rawTime, &tmVal);
    if (!ok) {
        return false;
    }

    dt->year       = tmVal.tm_year + 1900;
    dt->month      = tmVal.tm_mon + 1;     // 1-12
    dt->day        = tmVal.tm_mday;        // 1-31
    dt->hour       = tmVal.tm_hour;        // 0-23
    dt->minute     = tmVal.tm_min;         // 0-59
    dt->second     = tmVal.tm_sec;         // 0-60
    dt->nanosecond = static_cast<int>(nanosecond);
    dt->day_of_week = tmVal.tm_wday;       // 0-6 (Sunday = 0)

    if (localTime) {
        // Compute UTC offset in seconds by comparing local fields to UTC epoch
        int64_t localDays = DaysFromCivil(dt->year, static_cast<unsigned>(dt->month), static_cast<unsigned>(dt->day));
        int64_t localAsUtcSeconds = localDays * 86400LL + dt->hour * 3600LL + dt->minute * 60LL + dt->second;
        dt->utc_offset = static_cast<int>(localAsUtcSeconds - seconds);
    } else {
        dt->utc_offset = 0;
    }

    return true;
}

bool Moss_DateTimeToTime(const Moss_DateTime* dt, Moss_Time* ticks) {
    if (!dt || !ticks) {
        return false;
    }

    if (dt->month < 1 || dt->month > 12) {
        return false;
    }
    int maxDays = Moss_GetDaysInMonth(dt->year, dt->month);
    if (dt->day < 1 || dt->day > maxDays) {
        return false;
    }
    if (dt->hour < 0 || dt->hour > 23 ||
        dt->minute < 0 || dt->minute > 59 ||
        dt->second < 0 || dt->second > 60 ||
        dt->nanosecond < 0 || dt->nanosecond >= NS_PER_SECOND) {
        return false;
    }

    int64_t days = DaysFromCivil(dt->year, static_cast<unsigned>(dt->month), static_cast<unsigned>(dt->day));
    int64_t totalSeconds = days * 86400LL + dt->hour * 3600LL + dt->minute * 60LL + dt->second;

    // Subtract UTC offset to normalize back to UTC
    totalSeconds -= static_cast<int64_t>(dt->utc_offset);

    *ticks = static_cast<Moss_Time>(totalSeconds * NS_PER_SECOND + dt->nanosecond);
    return true;
}

// ============================================================================
// Calendar helpers
// ============================================================================

int Moss_GetDaysInMonth(int year, int month) {
    if (month < 1 || month > 12) {
        return -1;
    }
    static constexpr int daysPerMonth[12] = {
        31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31
    };
    if (month == 2 && IsLeapYear(year)) {
        return 29;
    }
    return daysPerMonth[month - 1];
}

int Moss_GetDayOfYear(int year, int month, int day) {
    int maxDays = Moss_GetDaysInMonth(year, month);
    if (maxDays < 0 || day < 1 || day > maxDays) {
        return -1;
    }
    static constexpr int cumulativeDays[12] = {
        0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334
    };
    int doy = cumulativeDays[month - 1] + day;
    if (month > 2 && IsLeapYear(year)) {
        doy += 1;
    }
    // 1-based day of year (1 to 365/366). Subtract 1 if your API expects 0-based (0 to 364/365).
    return doy;
}

int Moss_GetDayOfWeek(int year, int month, int day) {
    int maxDays = Moss_GetDaysInMonth(year, month);
    if (maxDays < 0 || day < 1 || day > maxDays) {
        return -1;
    }
    // Tomohiko Sakamoto's algorithm: returns 0 = Sunday, 1 = Monday, ..., 6 = Saturday
    static constexpr int t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    int y = year - (month < 3 ? 1 : 0);
    return (y + y / 4 - y / 100 + y / 400 + t[month - 1] + day) % 7;
}

// ============================================================================
// Thread-safe formatting (writes into caller's buffer)
// ============================================================================

bool Moss_FormatTime(char* outBuf, size_t bufSize, const char* fmt, const Moss_DateTime* dt) {
    if (!outBuf || bufSize == 0 || !fmt || !dt) {
        return false;
    }

    // Default ISO-8601 format if empty string is passed
    if (fmt[0] == '\0') {
        fmt = "%Y-%m-%d %H:%M:%S";
    }

    std::tm tmVal{};
    tmVal.tm_year = dt->year - 1900;
    tmVal.tm_mon  = dt->month - 1;
    tmVal.tm_mday = dt->day;
    tmVal.tm_hour = dt->hour;
    tmVal.tm_min  = dt->minute;
    tmVal.tm_sec  = dt->second;

    int dow = Moss_GetDayOfWeek(dt->year, dt->month, dt->day);
    tmVal.tm_wday = (dow >= 0) ? dow : 0;

    int doy = Moss_GetDayOfYear(dt->year, dt->month, dt->day);
    tmVal.tm_yday = (doy >= 1) ? (doy - 1) : 0;
    tmVal.tm_isdst = -1;

    // std::strftime is thread-safe and respects bufSize bounds
    size_t written = std::strftime(outBuf, bufSize, fmt, &tmVal);
    if (written == 0) {
        outBuf[0] = '\0';
        return false;
    }

    return true;
}

bool Moss_FormatTimeNow(char* outBuf, size_t bufSize, const char* fmt, bool localTime) {
    Moss_Time now{};
    if (!Moss_GetCurrentTime(&now)) {
        return false;
    }

    Moss_DateTime dt{};
    if (!Moss_TimeToDateTime(now, &dt, localTime)) {
        return false;
    }

    return Moss_FormatTime(outBuf, bufSize, fmt, &dt);
}