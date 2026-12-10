#include "MPU9250_fixed.h"

#include <cassert>
#include <cstdio>
#include <limits>

uint32_t testMicros = 0;
SerialStub Serial;
TwoWire Wire;

struct Vector {
    float x, y, z;
};

// Inject sensor-axis readings at the default full scale of +/-16 g.
void setAcceleration(const Vector acceleration) {
    const float axes[] = {acceleration.x, acceleration.y, acceleration.z};
    for (size_t axis = 0; axis < 3; ++axis) {
        const auto counts = static_cast<int16_t>(std::lround(axes[axis] * 2048.0f));
        const auto encoded = static_cast<uint16_t>(counts);
        Wire.registers[0x68][ACCEL_XOUT_H + axis * 2] = encoded >> 8;
        Wire.registers[0x68][ACCEL_XOUT_H + axis * 2 + 1] = encoded & 0xff;
    }
}

void expectLinear(const MPU9250& imu, const Vector expected, float tolerance = 0.0003f) {
    assert(imu.hasValidLinearAcceleration());
    assert(std::fabs(imu.getLinearAccX() - expected.x) < tolerance);
    assert(std::fabs(imu.getLinearAccY() - expected.y) < tolerance);
    assert(std::fabs(imu.getLinearAccZ() - expected.z) < tolerance);
}

// Generate a stationary reading using independent roll/pitch geometry.
void testPose(MPU9250& imu, float roll, float pitch, float yaw,
              const Vector motion = {0, 0, 0}, float quaternionScale = 1.0f) {
    const float r = roll * DEG_TO_RAD;
    const float p = pitch * DEG_TO_RAD;
    const float y = yaw * DEG_TO_RAD;

    setAcceleration({std::sin(p) + motion.x,
                     std::sin(r) * std::cos(p) + motion.y,
                     std::cos(r) * std::cos(p) + motion.z});
    imu.update_accel_gyro();

    const float sr = std::sin(r / 2), cr = std::cos(r / 2);
    const float sp = std::sin(p / 2), cp = std::cos(p / 2);
    const float sy = std::sin(y / 2), cy = std::cos(y / 2);
    imu.update_rpy(quaternionScale * (cr * cp * cy + sr * sp * sy),
                   quaternionScale * (sr * cp * cy - cr * sp * sy),
                   quaternionScale * (cr * sp * cy + sr * cp * sy),
                   quaternionScale * (cr * cp * sy - sr * sp * cy));
    expectLinear(imu, motion);
    assert(std::isfinite(imu.getPitch()));
}

int main() {
    Wire.registers[0x68][WHO_AM_I_MPU9250] = 0x71;
    Wire.registers[0x0c][AK8963_WHO_AM_I] = 0x48;
    Wire.registers[0x0c][AK8963_ASAX] = 128;
    Wire.registers[0x0c][AK8963_ASAX + 1] = 128;
    Wire.registers[0x0c][AK8963_ASAX + 2] = 128;
    Wire.registers[0x68][INT_STATUS] = 1;

    MPU9250 imu;
    assert(imu.setup(0x68));
    assert(!imu.hasValidLinearAcceleration());

    testPose(imu, 0, 0, 0);
    testPose(imu, 30, 0, 0);
    testPose(imu, -30, 0, 0);
    testPose(imu, 0, 30, 0);
    testPose(imu, 0, -30, 0);
    testPose(imu, 25, -40, 85);
    testPose(imu, 180, 0, 0);
    testPose(imu, 0, 90, 0);
    testPose(imu, 25, -40, 85, {0.3f, -0.2f, 0.1f}, -2.0f);

    imu.update_rpy(0, 0, 0, 0);
    assert(!imu.hasValidLinearAcceleration());
    imu.update_rpy(std::numeric_limits<float>::quiet_NaN(), 0, 0, 0);
    assert(!imu.hasValidLinearAcceleration());

    // At level with a +X magnetic reference the Madgwick correction is exactly zero.
    setAcceleration({0, 0, 1});
    Wire.registers[0x0c][AK8963_ST1] = 1;
    Wire.registers[0x0c][AK8963_XOUT_L + 2] = 100;
    testMicros += 5000;
    assert(imu.update());
    expectLinear(imu, {0, 0, 0});
    assert(std::fabs(imu.getQuaternionW() - 1.0f) < 1e-6f);

    // The same default filter must also converge when the sensor is held tilted.
    setAcceleration({0, 0.5f, std::sqrt(0.75f)});
    for (int sample = 0; sample < 400; ++sample) {
        testMicros += 5000;
        assert(imu.update());
    }
    expectLinear(imu, {0, 0, 0}, 0.01f);

    Wire.shortAccelRead = true;
    setAcceleration({1, 0, 0});
    assert(!imu.update());
    assert(!imu.hasValidLinearAcceleration());
    assert(imu.getAccX() == 0);
    Wire.shortAccelRead = false;

    imu.ahrs(false);
    assert(imu.update());
    assert(!imu.hasValidLinearAcceleration());
    imu.ahrs(true);
    assert(!imu.hasValidLinearAcceleration());
    testMicros += 5000;
    assert(imu.update());
    assert(imu.hasValidLinearAcceleration());
    std::puts("Gravity compensation tests passed");
}
