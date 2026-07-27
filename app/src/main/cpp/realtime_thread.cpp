#include "realtime_thread.h"

#include <pthread.h>
#include <sys/resource.h>
#include <unistd.h>

namespace androidfilter {

namespace {

bool tryRealtimeScheduling() {
    sched_param param{};
    param.sched_priority = 10; // modest; leaves headroom above/below the OS's own RT work
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0;
}

bool tryElevatedNiceValue() {
    // -19 matches ANDROID_PRIORITY_URGENT_AUDIO from bionic's
    // <sys/resource.h>: the highest scheduling priority third-party apps
    // can set on their own threads without a privileged permission.
    constexpr int kUrgentPriority = -19;
    return setpriority(PRIO_PROCESS, gettid(), kUrgentPriority) == 0;
}

} // namespace

bool elevateCurrentThreadPriority() {
    bool realtime = tryRealtimeScheduling();
    bool niceElevated = tryElevatedNiceValue();
    return realtime || niceElevated;
}

} // namespace androidfilter
