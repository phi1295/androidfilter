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

// Converts barometric pressure (hPa) to altitude (meters) via the standard
// international barometric formula, referenced against the standard
// sea-level pressure constant (1013.25 hPa). The *absolute* value this
// returns drifts with local weather (a passing pressure system can shift it
// by tens of meters), so callers should treat it as a precise relative
// measure and re-anchor its offset against an independent absolute
// reference (e.g. GPS altitude) periodically -- see SensorEngine's
// baroOffsetMeters_.
double pressureAltitudeMeters(double pressureHpa);

} // namespace androidfilter
