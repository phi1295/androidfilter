package com.androidfilter.app;

import com.androidfilter.app.PositionUpdate;

// Implemented by any app (including this one's own MainActivity) that wants
// live push updates from the dead-reckoning filter, instead of polling
// IDeadReckoningService.getLastPosition().
oneway interface IPositionUpdateListener {
    void onPositionUpdate(in PositionUpdate update);
}
