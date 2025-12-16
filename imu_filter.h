#ifndef IMU_FILTER_H
#define IMU_FILTER_H

// Minimal Madgwick AHRS implementation (header-only)
// Usage:
//   MadgwickFilter f(0.1); // beta
//   f.update(gx, gy, gz, ax, ay, az, dt); // gx.. in rad/s, ax.. in m/s^2 (or normalized), dt in seconds
//   auto q = f.getQuaternion(); // {w, x, y, z}

#include <array>
#include <cmath>
#include <mutex>

class MadgwickFilter {
public:
    explicit MadgwickFilter(double beta = 0.1)
        : beta_(beta)
    {
        reset();
    }

    void reset() {
        std::lock_guard<std::mutex> lk(mutex_);
        q0_ = 1.0;
        q1_ = q2_ = q3_ = 0.0;
    }

    // gx,gy,gz in rad/s ; ax,ay,az raw accel (will be normalized internally) ; dt seconds
    void update(double gx, double gy, double gz,
                double ax, double ay, double az,
                double dt)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        // Short name local copies
        double q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;
        double recipNorm;
        double s0, s1, s2, s3;
        double qDot1, qDot2, qDot3, qDot4;

        // Normalize accelerometer measurement
        double norm = std::sqrt(ax*ax + ay*ay + az*az);
        if (norm == 0.0) return; // invalid data
        ax /= norm; ay /= norm; az /= norm;

        // Rate of change of quaternion from gyroscope
        qDot1 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
        qDot2 = 0.5 * ( q0 * gx + q2 * gz - q3 * gy);
        qDot3 = 0.5 * ( q0 * gy - q1 * gz + q3 * gx);
        qDot4 = 0.5 * ( q0 * gz + q1 * gy - q2 * gx);

        // Auxiliary variables to avoid repeated arithmetic
        double _2q0 = 2.0 * q0;
        double _2q1 = 2.0 * q1;
        double _2q2 = 2.0 * q2;
        double _2q3 = 2.0 * q3;
        double _4q0 = 4.0 * q0;
        double _4q1 = 4.0 * q1;
        double _4q2 = 4.0 * q2;
        double _8q1 = 8.0 * q1;
        double _8q2 = 8.0 * q2;
        double q0q0 = q0 * q0;
        double q1q1 = q1 * q1;
        double q2q2 = q2 * q2;
        double q3q3 = q3 * q3;

        // Gradient decent algorithm corrective step
        double f1 = _2q1 * q3 - _2q0 * q2 - ax;
        double f2 = _2q0 * q1 + _2q2 * q3 - ay;
        double f3 = 1.0 - _2q1 * q1 - _2q2 * q2 - az;

        s0 = -_2q2 * f1 + _2q1 * f2;
        s1 =  _2q3 * f1 + _2q0 * f2 - _4q1 * f3;
        s2 = -_2q0 * f1 + _2q3 * f2 - _4q2 * f3;
        s3 =  _2q1 * f1 + _2q2 * f2;

        // Normalize step magnitude
        recipNorm = std::sqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3);
        if (recipNorm > 0.0) {
            s0 /= recipNorm;
            s1 /= recipNorm;
            s2 /= recipNorm;
            s3 /= recipNorm;
        } else {
            s0 = s1 = s2 = s3 = 0.0;
        }

        // Apply feedback step
        qDot1 -= beta_ * s0;
        qDot2 -= beta_ * s1;
        qDot3 -= beta_ * s2;
        qDot4 -= beta_ * s3;

        // Integrate rate of change of quaternion to yield quaternion
        q0 += qDot1 * dt;
        q1 += qDot2 * dt;
        q2 += qDot3 * dt;
        q3 += qDot4 * dt;

        // Normalize quaternion
        recipNorm = std::sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
        if (recipNorm > 0.0) {
            q0 /= recipNorm;
            q1 /= recipNorm;
            q2 /= recipNorm;
            q3 /= recipNorm;
        } else {
            // fallback to identity
            q0 = 1.0; q1 = q2 = q3 = 0.0;
        }

        // Store back
        q0_ = q0; q1_ = q1; q2_ = q2; q3_ = q3;
    }

    std::array<double,4> getQuaternion() const {
        std::lock_guard<std::mutex> lk(mutex_);
        return { q0_, q1_, q2_, q3_ };
    }

    void setBeta(double beta) {
        std::lock_guard<std::mutex> lk(mutex_);
        beta_ = beta;
    }

    double beta() const {
        std::lock_guard<std::mutex> lk(mutex_);
        return beta_;
    }

private:
    // quaternion of sensor frame relative to earth frame: q = [w, x, y, z]
    double q0_{1.0}, q1_{0.0}, q2_{0.0}, q3_{0.0};
    double beta_{0.1};
    mutable std::mutex mutex_;
};

#endif // IMU_FILTER_H