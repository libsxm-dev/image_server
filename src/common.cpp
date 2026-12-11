#include "common.h"

#include <sys/time.h>

#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace nxis {

void logMessage(LogLevel level, const char* fmt, ...) {
    char msg[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(msg, sizeof(msg), fmt, ap);
    va_end(ap);

    timeval tv;
    gettimeofday(&tv, nullptr);
    tm tmv;
    localtime_r(&tv.tv_sec, &tmv);

    const char* tag = level == LogLevel::Info ? "INFO " : (level == LogLevel::Warn ? "WARN " : "ERROR");

    // 先拼成一整行再一次性写出，避免多线程日志互相穿插
    char line[1200];
    int n = snprintf(line, sizeof(line), "[%02d:%02d:%02d.%03d] [%s] %s\n", tmv.tm_hour, tmv.tm_min, tmv.tm_sec,
                     static_cast<int>(tv.tv_usec / 1000), tag, msg);
    if (n < 0) return;
    if (n >= static_cast<int>(sizeof(line))) n = sizeof(line) - 1;
    fwrite(line, 1, static_cast<size_t>(n), stderr);
}

void setCurrentThreadName(const std::string& name) {
    pthread_setname_np(pthread_self(), name.substr(0, 15).c_str());
}

std::string errnoString(int err) {
    char buf[128];
    buf[0] = '\0';
    // g++ 在 Linux 下默认定义 _GNU_SOURCE，这里是 GNU 版本的 strerror_r（返回 char*）
    const char* s = strerror_r(err, buf, sizeof(buf));
    return std::string(s ? s : "unknown error") + " (errno " + std::to_string(err) + ")";
}

MonoCondMutex::MonoCondMutex() {
    pthread_mutex_init(&mutex_, nullptr);
    pthread_condattr_t attr;
    pthread_condattr_init(&attr);
    pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
    pthread_cond_init(&cond_, &attr);
    pthread_condattr_destroy(&attr);
}

MonoCondMutex::~MonoCondMutex() {
    pthread_cond_destroy(&cond_);
    pthread_mutex_destroy(&mutex_);
}

bool MonoCondMutex::waitUntil(int64_t deadlineNs) {
    if (deadlineNs < 0) deadlineNs = 0;
    timespec ts;
    ts.tv_sec = static_cast<time_t>(deadlineNs / 1000000000LL);
    ts.tv_nsec = static_cast<long>(deadlineNs % 1000000000LL);
    int rc = pthread_cond_timedwait(&cond_, &mutex_, &ts);
    return rc != ETIMEDOUT;
}

}  // namespace nxis
