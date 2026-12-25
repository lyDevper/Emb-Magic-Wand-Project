#include "ConductorEngine.h"

#include <algorithm>
#include <cmath>
#include <limits>

void ConductorEngine::reset() {
    cursor_ = Cursor{};
    hasTimestamp_ = false;
    needsPrime_ = true;
    deltaTime_s_ = 0;
    outputValid_ = false;
    heightMatrix_.setZero();
    onReset();
}

bool ConductorEngine::setPhysics(const PhysicsParams& physics) {
    if (!std::isfinite(physics.mass) || physics.mass <= 0 ||
        !std::isfinite(physics.viscosity) || physics.viscosity < 0) {
        return false;
    }
    physics_ = physics;
    return true;
}

bool ConductorEngine::setSurface(const SurfaceParams& surface) {
    if (!std::isfinite(surface.depth) || surface.depth < 0 || surface.depth > 1 ||
        !std::isfinite(surface.radius) || surface.radius <= 0) {
        return false;
    }
    surface_ = surface;
    return true;
}

bool ConductorEngine::update(const MotionData& motion) {
    // Unsigned differences allow micros() to wrap. Reject delayed packets
    // before inspecting Home so they cannot restore an obsolete reference.
    const uint32_t elapsed_us = motion.timestamp_us - timestamp_us_;
    if (hasTimestamp_ && (elapsed_us == 0 || elapsed_us >= 0x80000000u)) {
        return false;
    }
    if (hasTimestamp_ && motion.homeId != homeId_) {
        reset();
    }

    // Never apply a new force retroactively across missing sample time.
    deltaTime_s_ = 0;
    if (!needsPrime_ && !motion.gapBefore && elapsed_us <= 250000) {
        deltaTime_s_ = elapsed_us * 1e-6f;
    }
    timestamp_us_ = motion.timestamp_us;
    homeId_ = motion.homeId;
    hasTimestamp_ = true;
    needsPrime_ = true;
    if (!calculateDynamics(motion, deltaTime_s_)) {
        return false;
    }

    // An incomplete custom renderer must never publish leftover motor values.
    nextHeightMatrix_.setConstant(std::numeric_limits<float>::quiet_NaN());
    generateHeightMatrix();
    if (!nextHeightMatrix_.allFinite()) {
        return false;
    }
    heightMatrix_ = nextHeightMatrix_.cwiseMax(0.0f).cwiseMin(1.0f);
    needsPrime_ = false;
    outputValid_ = true;
    return true;
}

void ConductorEngine::integrateCursor(const Vector2& force, float dt_s) {
    if (dt_s <= 0) {
        return;
    }

    // Exact constant-force solution of m dv/dt = F - b v. Short steps
    // limit penetration at walls. Double precision protects the difference
    // between step and velocityWeight when damping is small.
    const int steps = static_cast<int>(std::ceil(dt_s / 0.01f));
    const double step = static_cast<double>(dt_s) / steps;
    const double rate = static_cast<double>(physics_.viscosity) / physics_.mass;
    double velocityWeight = step;
    double positionWeight = step * step / 2;
    if (rate * step > 1e-8) {
        velocityWeight = -std::expm1(-rate * step) / rate;
        positionWeight = (step - velocityWeight) / rate;
    }

    for (int i = 0; i < steps; ++i) {
        const Vector2 acceleration = (force - physics_.viscosity * cursor_.velocity)
                                   / physics_.mass;
        cursor_.position += static_cast<float>(step) * cursor_.velocity
                          + static_cast<float>(positionWeight) * acceleration;
        cursor_.velocity += static_cast<float>(velocityWeight) * acceleration;
        resolveBoundary();
    }
}

void ConductorEngine::resolveBoundary() {
    // Inelastic contact removes only outward motion. Preserve wall sliding.
    for (int axis = 0; axis < 2; ++axis) {
        float& position = cursor_.position[axis];
        float& velocity = cursor_.velocity[axis];
        position = std::clamp(position, 0.0f, 4.0f);
        if ((position == 0 && velocity < 0) || (position == 4 && velocity > 0)) {
            velocity = 0;
        }
    }
}

float ConductorEngine::evaluateSurface(float x, float y) const {
    // Gaussian valley with continuous minimum 1 - depth at the cursor.
    const Vector2 offset = (Vector2(x, y) - cursor_.position) / surface_.radius;
    return 1 - surface_.depth * std::exp(-0.5f * offset.squaredNorm());
}

void ConductorEngine::discretizeSurface() {
    // MATLAB convention: high Y in row zero, increasing X across columns.
    for (int row = 0; row < 4; ++row) {
        for (int col = 0; col < 4; ++col) {
            nextHeightMatrix_(row, col) = evaluateSurface(col + 0.5f, 3.5f - row);
        }
    }
}
