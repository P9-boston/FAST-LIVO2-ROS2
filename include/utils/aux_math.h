#ifndef AUX_MATH_H
#define AUX_MATH_H

// ROS-free math helpers used by the optional aux sensor pipeline (GPS/baro/compass).
// Kept in a separate header because the `utils` library target does not link rclcpp,
// while utils.h pulls in rclcpp/tf2 headers.

#include <Eigen/Core>

// WGS84 LLA (lat/lon in degrees, alt in meters) -> local ENU (meters) relative to an
// origin LLA, via ECEF. Used by the optional GPS pipeline.
Eigen::Vector3d llaToEnu(double lat_deg, double lon_deg, double alt_m,
                         double origin_lat_deg, double origin_lon_deg, double origin_alt_m);

// Wrap an angle to (-pi, pi]. Used by the optional compass (mag) yaw residual.
double wrapToPi(double angle);

#endif // AUX_MATH_H
