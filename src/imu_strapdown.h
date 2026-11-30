#pragma once

#include <cmath>
#include <stdexcept>
#include <Eigen/Geometry>

// The body-frame rotation one integration interval adds: a rotation of body_rate * dt about
// body_rate (the exact exponential). Body-frame increments postmultiply the body-to-world
// attitude, so the step depends on the interval only, not on the attitude.
inline Eigen::Quaterniond body_gyro_step(const Eigen::Vector3d& body_rate, double dt)
{
    const double speed = body_rate.norm();
    if (speed * dt < 1e-12)
        return Eigen::Quaterniond::Identity();
    return Eigen::Quaterniond(Eigen::AngleAxisd(speed * dt, body_rate / speed));
}

inline Eigen::Quaterniond integrate_body_gyro(const Eigen::Quaterniond& attitude,
                                             const Eigen::Vector3d& body_rate, double dt)
{
    if (!attitude.coeffs().allFinite() || attitude.norm() < 1e-6 ||
        !body_rate.allFinite() || !std::isfinite(dt) || dt < 0)
        throw std::invalid_argument("invalid gyro attitude integration input");
    return (attitude * body_gyro_step(body_rate, dt)).normalized();
}
