#pragma once

namespace androidfilter {

struct GeoOrigin {
    double latitudeDeg = 0.0;
    double longitudeDeg = 0.0;
    double altitudeMeters = 0.0;
    bool valid = false;
};

struct LocalPosition {
    double east = 0.0;
    double north = 0.0;
    double up = 0.0;
};

// Converts a WGS84 lat/lon/alt fix into local East-North-Up meters relative
// to `origin`, using an equirectangular (flat-earth) approximation. Accurate
// to a small fraction of a percent over the few-kilometer spans typical of
// phone dead reckoning; not intended for long-range/global-scale navigation.
LocalPosition toLocalEnu(const GeoOrigin& origin, double latitudeDeg, double longitudeDeg, double altitudeMeters);

} // namespace androidfilter
