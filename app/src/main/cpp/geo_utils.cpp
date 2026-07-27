#include "geo_utils.h"

#include <cmath>

namespace androidfilter {

namespace {
constexpr double kEarthRadiusMeters = 6378137.0; // WGS84 semi-major axis
constexpr double kDegToRad = M_PI / 180.0;
} // namespace

LocalPosition toLocalEnu(const GeoOrigin& origin, double latitudeDeg, double longitudeDeg, double altitudeMeters) {
    double dLat = (latitudeDeg - origin.latitudeDeg) * kDegToRad;
    double dLon = (longitudeDeg - origin.longitudeDeg) * kDegToRad;
    double refLatRad = origin.latitudeDeg * kDegToRad;

    LocalPosition p;
    p.north = dLat * kEarthRadiusMeters;
    p.east = dLon * kEarthRadiusMeters * std::cos(refLatRad);
    p.up = altitudeMeters - origin.altitudeMeters;
    return p;
}

} // namespace androidfilter
