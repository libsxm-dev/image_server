// 公共工具：单调时钟、日志、线程命名、基于 CLOCK_MONOTONIC 的条件变量
#pragma once

#include <pthread.h>

#include <cstdint>
#include <ctime>
#include <mutex>
#include <string>

namespace nxis {

// 单调时钟（纳秒）。所有超时/节拍都基于它，不受系统时间跳变（NTP 校时等）影响。
inline int64_t nowNs() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

enum class LogLevel { Info, Warn, Error };

// 线程安全的带时间戳日志（输出到 stderr）
void logMessage(LogLevel level, const char* fmt, ...) __attribute__((format(printf, 2, 3)));

#define NXIS_LOGI(...) ::nxis::logMessage(::nxis::LogLevel::Info, __VA_ARGS__)
#define NXIS_LOGW(...) ::nxis::logMessage(::nxis::LogLevel::Warn, __VA_ARGS__)
#define NXIS_LOGE(...) ::nxis::logMessage(::nxis::LogLevel::Error, __VA_ARGS__)

// 设置当前线程名（方便 top -H / htop 观察），超过 15 个字符会被截断
void setCurrentThreadName(const std::string& name);

// 线程安全的 strerror
std::string errnoString(int err);

// 互斥锁 + 条件变量，条件变量绑定 CLOCK_MONOTONIC。
// 不使用 std::condition_variable 的定时等待：旧版 libstdc++（如 GCC 9）会把
// steady_clock 的等待换算成系统时钟，系统时间被回拨时会导致等待被拉长。
class MonoCondMutex {
public:
    MonoCondMutex();
    ~MonoCondMutex();
    MonoCondMutex(const MonoCondMutex&) = delete;
    MonoCondMutex& operator=(const MonoCondMutex&) = delete;

    void lock() { pthread_mutex_lock(&mutex_); }
    void unlock() { pthread_mutex_unlock(&mutex_); }

    void notifyAll() { pthread_cond_broadcast(&cond_); }

    // 以下两个函数要求调用者已持有锁；可能出现虚假唤醒，调用者需循环检查条件
    void wait() { pthread_cond_wait(&cond_, &mutex_); }
    // 等到被唤醒或到达绝对时间 deadlineNs（nowNs() 时间轴）；超时返回 false
    bool waitUntil(int64_t deadlineNs);

private:
    pthread_mutex_t mutex_;
    pthread_cond_t cond_;
};

// 帧事件：发布者每发布一帧就调用 publish()，等待者用 waitFor() 等新帧或超时。
class FrameEvent {
public:
    // 发布一帧：计数加一并唤醒所有等待者。
    void publish() {
        std::lock_guard<MonoCondMutex> lk(cm_);
        ++count_;
        cm_.notifyAll();
    }

    // 当前已发布的帧数
    uint64_t count() const {
        std::lock_guard<MonoCondMutex> lk(cm_);
        return count_;
    }

    // 等到“相对 base 又发布了 need 帧”（即 count() - base >= need），或到达绝对时间 deadlineNs（nowNs() 时间轴）。
    // 返回当前计数（超时也返回当前值）。base 必须来自 count()，need 为 0 时立即返回。
    uint64_t waitFor(uint64_t base, uint64_t need, int64_t deadlineNs) const {
        std::lock_guard<MonoCondMutex> lk(cm_);
        while (count_ - base < need && nowNs() < deadlineNs) cm_.waitUntil(deadlineNs);
        return count_;
    }

private:
    mutable MonoCondMutex cm_;
    uint64_t count_ = 0;
};

}  // namespace nxis
