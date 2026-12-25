#pragma once

#include "MotionData.h"

// One virtual stage. Call update and read the resulting targets in one task.
class ConductorEngine {
public:
    using Vector2 = Eigen::Vector2f;
    using HeightMatrix = Eigen::Matrix4f;

    struct Cursor {
        Vector2 position = Vector2(2, 2);  // cells
        Vector2 velocity = Vector2::Zero();  // cells/s
    };

    struct PhysicsParams {
        float mass = 1; // virtual mass of the curcor; มวลสมมติของ cursor จุดที่หุบเหวยุบลง
        float viscosity = 5; // คามหนืดสมมติ
    };

    struct SurfaceParams {
        float depth = 1; // ความลึกของหลุมที่ยุบตรง cursor
        float radius = 0.8f;  // cells ; ปรับความกว้างของผิวโค้งหลุม
    };

    virtual ~ConductorEngine() = default;

    // True only when this sample publishes a complete matrix.
    bool update(const MotionData& motion);

    // Start a new sender timeline, retaining the configured parameters.
    void reset();

    // Invalid settings leave the previous parameters intact.
    bool setPhysics(const PhysicsParams& physics);
    bool setSurface(const SurfaceParams& surface);

    // These views belong to this instance. Copy before the next update.
    const Cursor& get_cursor() const { return cursor_; }
    const HeightMatrix& get_heightMatrix() const { return heightMatrix_; }
    float get_deltaTime() const { return deltaTime_s_; }
    bool hasValidOutput() const { return outputValid_; }

protected:
    Cursor cursor_;
    PhysicsParams physics_;
    SurfaceParams surface_;
    HeightMatrix nextHeightMatrix_;

    // Return false to hold the previous frame and re-prime on fresh input.
    // The default stationary cursor supports effects that only render heights.
    virtual bool calculateDynamics(const MotionData&, float) { return true; }

    // Override the landscape or replace sampling with a full 16-cell effect.
    virtual float evaluateSurface(float x, float y) const;
    virtual void generateHeightMatrix() { discretizeSurface(); }

    // Clear effect-specific history after the common state has been reset.
    virtual void onReset() {}

    // Advance under constant force, resolving wall contact at each substep.
    void integrateCursor(const Vector2& force, float dt_s);
    void resolveBoundary();

    // Evaluate the continuous surface once per physical motor center.
    void discretizeSurface();

private:
    HeightMatrix heightMatrix_ = HeightMatrix::Zero();
    uint32_t timestamp_us_ = 0;
    uint32_t homeId_ = 0;
    float deltaTime_s_ = 0;
    bool hasTimestamp_ = false;
    bool needsPrime_ = true;
    bool outputValid_ = false;
};
