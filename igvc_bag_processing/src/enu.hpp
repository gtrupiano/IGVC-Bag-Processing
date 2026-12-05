#pragma once
#include <eigen3/Eigen/Dense>

static constexpr double EARTH_RADIUS = 6378137.0;
static constexpr double EARTH_DEVIATION_FROM_SPHERE_SQUARED = 6.6943799014e-3;
static constexpr double DEG2RAD = (M_PI / 180.0);


// Converts latitude, longitude, and altitude to x,y,z with respect to earths center
Eigen::Vector3d llh_to_ecef(const double& lat_deg, const double& lon_deg, const double& alt)
{
    double lat = DEG2RAD * lat_deg;
    double lon = DEG2RAD * lon_deg;
    
    double earthCurvatureAdjustment = EARTH_RADIUS / sqrt(1.0 - EARTH_DEVIATION_FROM_SPHERE_SQUARED * sin(lat) * sin(lat));
    
    Eigen::Vector3d ecef;
    ecef.x() = (earthCurvatureAdjustment + alt) * cos(lat) * cos(lon);
    ecef.y() = (earthCurvatureAdjustment + alt) * cos(lat) * sin(lon);
    ecef.z() = (earthCurvatureAdjustment * (1 - EARTH_DEVIATION_FROM_SPHERE_SQUARED) + alt) * sin(lat);
    return ecef;
}

// Calculates the rotation transform from ecef to enu using latitude and longitude.
Eigen::Matrix3d ecef_to_enu_rot_mat(const double& lat_deg, const double& lon_deg)
{
    double lat = DEG2RAD * lat_deg;
    double lon = DEG2RAD * lon_deg;

    Eigen::Matrix3d output;
    output <<  -sin(lon),                cos(lon),                0.0,
              (-sin(lat) * cos(lon)),  (-sin(lat) * sin(lon)),    cos(lat),
               (cos(lat) * cos(lon)),   (cos(lat) * sin(lon)),    sin(lat);

    return output;
}