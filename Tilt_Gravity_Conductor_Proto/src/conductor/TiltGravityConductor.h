#pragma once

#include "ConductorEngine.h"

// Tilt the stage using the Home-from-wand rotation. The cursor carries
// the inherited Gaussian valley and coasts under drag when the wand levels.
class TiltGravityConductor : public ConductorEngine {
public:
    struct Config {
        float gravity = 20;  // cells/s²
        float tiltBand_deg = 3;
        float tiltLimit_deg = 35;
        float smoothing_ms = 60;
    };

    // Retain the current cursor and restart filtering after a tuning change.
    bool setConfig(const Config& config);

    // Downhill tilt vector for comparison with MATLAB's info.tilt.
    const Vector2& get_filteredTilt_deg() const { return filteredTilt_deg_; }

protected:
    // Reject missing Home poses before advancing the cursor.
    bool calculateDynamics(const MotionData& motion, float dt_s) override;
    void onReset() override;

private:
    Config config_;
    Vector2 filteredTilt_deg_ = Vector2::Zero();
    bool hasFilteredTilt_ = false;

    // Project the wand's +Z axis into Home XY and filter the tilt vector.
    void updateTilt(const Eigen::Quaternionf& unitPose, float dt_s);

    // Remove the deadband continuously while preserving full-scale gravity.
    Vector2 calculateGravityForce() const;
};
