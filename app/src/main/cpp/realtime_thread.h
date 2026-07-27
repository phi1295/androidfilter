#pragma once

namespace androidfilter {

// Best-effort attempt to raise the calling thread's OS scheduling priority
// so the sensor/filter loop is scheduled ahead of ordinary app work and is
// less likely to be starved under CPU contention. Must be called from the
// thread that should be elevated -- priority is a per-thread OS attribute,
// not a per-process one.
//
// Tries, in order:
//   1. A real-time SCHED_FIFO policy. Normal (non-privileged) Android apps
//      don't have the capability to set this, so it fails silently on stock
//      devices; harmless to attempt.
//   2. The highest "nice" priority Android grants third-party app threads
//      without a special permission (the same tier low-latency audio
//      engines use for their callback thread).
//
// Neither tier is guaranteed on every device/ROM, so this is a mitigation
// against being scheduled behind less time-sensitive work -- not a hard
// real-time guarantee. It also does nothing about Doze/App Standby process
// suspension, which is a separate concern handled by running inside a
// foreground service (see DeadReckoningService).
//
// Returns true if any elevation attempt succeeded.
bool elevateCurrentThreadPriority();

} // namespace androidfilter
