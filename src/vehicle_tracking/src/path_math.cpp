#include "vehicle_tracking/path_math.hpp"

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <geometry_msgs/msg/quaternion.hpp>

#include <boost/math/special_functions/ellint_2.hpp>
#include <boost/math/tools/roots.hpp>

// q = (x, y, z, w) to express 3d orientation (can be represented in axis/angle form)
// Quaternion encodes a 3D rotation
// Used to rotate sine-wave tracking path to follow ground vehicle
double quatToYaw(const geometry_msgs::msg::Quaternion& q) {
    // Standard ZYX yaw extraction. The simulator publishes planar motion, but
    // this remains valid when small roll/pitch terms are present.
    // sin(yaw angle)
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    // cos(yaw angle) 
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

double radToDeg(double radians) {
    return radians * (180.0 / M_PI);
}

double solveAmplitude(double speed_ratio){
    // A straight sine path has length ratio 1.0. If the aircraft is not faster
    // than the GV, no lateral sweep can be sustained without falling behind.
    // Checks that aircraft is at least as fast as the GV
    if (speed_ratio < 1.0) {
        return 0.0;
    }

    // Equation to solve, equal to speed ratio 
    auto f = [speed_ratio](double Ap) {
        double Ap2 = Ap * Ap;
        double m = Ap2 / (1.0 + Ap2);  // elliptic integral parameter m
        double k = std::sqrt(m);       // Boost takes modulus k where m = k^2
        // Relationship between sine-wave geometry and path length
        // Finds arc length relative to forward distance (extra distance) 
        double E = boost::math::ellint_2(k);   
        // Theoretial path-length ratio with trial Ap
        double lhs = (2.0 / M_PI) * std::sqrt(1.0 + Ap2) * E; 
        // Differene between theoretial path-length ratio and actual speed ratio
        return lhs - speed_ratio;
    };

    // Initial interval for solution 
    double a = 0.0; // Straight line, f(0) = 1 - sigma <= 0
    double b = std::max(5.0, 2.0 * M_PI * speed_ratio); // Somewhat random?

    // Expand upper bound until sign change occurs
    // Bracketing the root 
    while (f(b) < 0.0) {
        b *= 2.0;
        if (!std::isfinite(b) || b > 1e6) {
            throw std::runtime_error("Failed to bracket amplitude root.");
        }
    }

    // TOMS748 is a robust bracketed root solver; the returned interval is small
    // enough that the midpoint is the desired dimensionless amplitude A'.
    std::uintmax_t max_iter = 64;
    auto tol = boost::math::tools::eps_tolerance<double>(48);
    auto result = boost::math::tools::toms748_solve(f, a, b, tol, max_iter);

    return 0.5 * (result.first + result.second);
}
