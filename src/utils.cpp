// utils.cpp
#include <utils/aux_math.h>
#include <vector>
#include <cstdint> // for int64_t
#include <limits>  // for std::numeric_limits
#include <stdexcept> // for std::out_of_range
#include <cmath>

std::vector<int> convertToIntVectorSafe(const std::vector<int64_t>& int64_vector) {
    std::vector<int> int_vector;
    int_vector.reserve(int64_vector.size()); // 预留空间以提高效率

    for (int64_t value : int64_vector) {
        if (value < std::numeric_limits<int>::min() || value > std::numeric_limits<int>::max()) {
            throw std::out_of_range("Value is out of range for int");
        }
        int_vector.push_back(static_cast<int>(value));
    }

    return int_vector;
}

// WGS84 LLA -> ECEF -> local ENU relative to the origin LLA (standard geodetic conversion).
Eigen::Vector3d llaToEnu(double lat_deg, double lon_deg, double alt_m,
                         double origin_lat_deg, double origin_lon_deg, double origin_alt_m) {
    constexpr double kA = 6378137.0;                 // WGS84 semi-major axis [m]
    constexpr double kF = 1.0 / 298.257223563;       // WGS84 flattening
    constexpr double kE2 = kF * (2.0 - kF);          // first eccentricity squared
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;

    auto llaToEcef = [&](double lat_d, double lon_d, double h) {
        const double lat = lat_d * kDeg2Rad;
        const double lon = lon_d * kDeg2Rad;
        const double sin_lat = std::sin(lat), cos_lat = std::cos(lat);
        const double n = kA / std::sqrt(1.0 - kE2 * sin_lat * sin_lat); // prime vertical radius
        Eigen::Vector3d ecef;
        ecef.x() = (n + h) * cos_lat * std::cos(lon);
        ecef.y() = (n + h) * cos_lat * std::sin(lon);
        ecef.z() = (n * (1.0 - kE2) + h) * sin_lat;
        return ecef;
    };

    const Eigen::Vector3d ecef = llaToEcef(lat_deg, lon_deg, alt_m);
    const Eigen::Vector3d ecef0 = llaToEcef(origin_lat_deg, origin_lon_deg, origin_alt_m);

    const double lat0 = origin_lat_deg * kDeg2Rad;
    const double lon0 = origin_lon_deg * kDeg2Rad;
    Eigen::Matrix3d rot_ecef_to_enu;
    rot_ecef_to_enu << -std::sin(lon0), std::cos(lon0), 0.0,
                       -std::sin(lat0) * std::cos(lon0), -std::sin(lat0) * std::sin(lon0), std::cos(lat0),
                        std::cos(lat0) * std::cos(lon0),  std::cos(lat0) * std::sin(lon0), std::sin(lat0);
    return rot_ecef_to_enu * (ecef - ecef0);
}

// Wrap an angle to (-pi, pi].
double wrapToPi(double angle) {
    constexpr double kPi = 3.14159265358979323846;
    double a = std::fmod(angle + kPi, 2.0 * kPi);
    if (a < 0.0) a += 2.0 * kPi;
    return a - kPi;
}
