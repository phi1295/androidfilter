package com.androidfilter.app;

import com.androidfilter.app.IPositionUpdateListener;
import com.androidfilter.app.PositionUpdate;

// Cross-process API exposed by DeadReckoningService. Any app on the device
// can bind to this (see the README for the exact Intent/permission), so
// only one process on the phone needs to run the native fusion engine at
// all -- everyone else just consumes its output.
interface IDeadReckoningService {
    void registerListener(IPositionUpdateListener listener);
    void unregisterListener(IPositionUpdateListener listener);

    // On-demand pull, for clients that don't want to register a listener
    // (e.g. a one-off read). Prefer registerListener for anything that
    // needs to track motion continuously.
    PositionUpdate getLastPosition();
}
