// Runs a function on a thread with a stack as large as a Linux thread has.
//
// ORB-SLAM3 was written for Linux, where every thread gets 8 MB of stack. On iOS and macOS
// a thread other than the main one gets 512 kB, and ORB-SLAM3 puts more than that on the
// stack in places (found on a phone: Tracking::CreateInitialMapMonocular overflowed it).
// Its own threads (local mapping, loop closing, global bundle adjustment) are started
// through this, so they have the room they have on Linux.
#pragma once
#include <pthread.h>
#include <functional>

namespace orbslam3_stack {

inline void* enter(void* f) {
    (*static_cast<std::function<void()>*>(f))();
    return nullptr;
}

/// Calls `work` on a new thread with 16 MB of stack and waits for it to return.
inline void run(std::function<void()> work) {
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, size_t(16) << 20);
    pthread_t thread;
    if (pthread_create(&thread, &attr, enter, &work) == 0) {
        pthread_join(thread, nullptr);
    } else {
        work();   // no such thread to be had: on this one, as before
    }
    pthread_attr_destroy(&attr);
}

}  // namespace orbslam3_stack
