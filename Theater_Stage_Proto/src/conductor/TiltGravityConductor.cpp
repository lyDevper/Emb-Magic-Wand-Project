#include "TiltGravityConductor.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr float radiansPerDegree = 0.01745329252f;
}

bool TiltGravityConductor::setConfig(const Config& config) {
    if (!std::isfinite(config.gravity) || config.gravity < 0 ||
        !std::isfinite(config.smoothing_ms) || config.smoothing_ms < 0 ||
        !(config.tiltBand_deg >= 0 && config.tiltBand_deg < config.tiltLimit_deg &&
          config.tiltLimit_deg <= 90)) {
        return false;
    }
    config_ = config;
    onReset();
    return true;
}

void TiltGravityConductor::onReset() {
    filteredTilt_deg_.setZero();
    hasFilteredTilt_ = false;
}

bool TiltGravityConductor::calculateDynamics(const MotionData& motion, float dt_s) {
    const float norm = motion.orientationHome.norm();
    if (!motion.orientationValid || !std::isfinite(norm) || norm < 1e-8f) {
        onReset();
        return false;
    }

    Eigen::Quaternionf pose = motion.orientationHome;
    pose.coeffs() /= norm;
    updateTilt(pose, dt_s);
    integrateCursor(calculateGravityForce(), dt_s);
    return true;
}

void TiltGravityConductor::updateTilt(const Eigen::Quaternionf& unitPose, float dt_s) {
    // Third rotation column. Positive pitch drives +X, positive roll drives -Y.
    const Eigen::Vector3f normal = unitPose * Eigen::Vector3f::UnitZ();
    const Vector2 downhill = normal.head<2>();
    const float horizontal = downhill.norm();
    Vector2 tilt_deg = Vector2::Zero();
    if (horizontal > 1e-10f) {
        const float angle_deg = std::atan2(horizontal, normal.z()) / radiansPerDegree;
        tilt_deg = downhill * (std::min(angle_deg, config_.tiltLimit_deg) / horizontal);
    }

    // Smooth the vector so the direction can cross the ±180 degree seam.
    if (hasFilteredTilt_ && dt_s > 0 && config_.smoothing_ms > 0) {
        const float weight = -std::expm1(-1000 * dt_s / config_.smoothing_ms);
        filteredTilt_deg_ += weight * (tilt_deg - filteredTilt_deg_);
    } else {
        filteredTilt_deg_ = tilt_deg;
    }
    hasFilteredTilt_ = true;
}

ConductorEngine::Vector2 TiltGravityConductor::calculateGravityForce() const {
    const float angle = filteredTilt_deg_.norm();
    const float band = config_.tiltBand_deg;
    const float limit = config_.tiltLimit_deg;
    if (angle <= band) {
        return Vector2::Zero();
    }

    // F = m g sin(theta), with [band, limit] remapped to [0, limit].
    const float effective_deg = (std::min(angle, limit) - band) * limit / (limit - band);
    const float force = physics_.mass * config_.gravity * std::sin(effective_deg * radiansPerDegree);
    return filteredTilt_deg_ * (force / angle);
}
