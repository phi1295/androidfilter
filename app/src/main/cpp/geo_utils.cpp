#include "geo_utils.h"

#include <cmath>

namespace androidfilter {

namespace {
constexpr double kEarthRadiusMeters = 6378137.0; // WGS84 semi-major axis
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kStandardSeaLevelPressureHpa = 1013.25;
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

GeoPosition toGeodetic(const GeoOrigin& origin, double eastMeters, double northMeters) {
    double refLatRad = origin.latitudeDeg * kDegToRad;
    double dLatRad = northMeters / kEarthRadiusMeters;
    double dLonRad = eastMeters / (kEarthRadiusMeters * std::cos(refLatRad));

    GeoPosition g;
    g.latitudeDeg = origin.latitudeDeg + dLatRad / kDegToRad;
    g.longitudeDeg = origin.longitudeDeg + dLonRad / kDegToRad;
    return g;
}

double pressureAltitudeMeters(double pressureHpa) {
    return 44330.0 * (1.0 - std::pow(pressureHpa / kStandardSeaLevelPressureHpa, 1.0 / 5.255));
}

} // namespace androidfilter
