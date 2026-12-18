#pragma once

#include <cstdint>
#ifdef ARDUINO
#include <ArduinoEigenDense.h>
#else
#include <Eigen/Dense>
#endif

// Decoded sample, independent of radio encoding. Construct Eigen quaternions
// in W,X,Y,Z order. Identity is meaningful only when the Home pose is valid.
struct MotionData {
    uint32_t timestamp_us = 0;
    Eigen::Quaternionf orientationHome = Eigen::Quaternionf::Identity();
    bool orientationValid = false;
    uint32_t homeId = 0;
    bool gapBefore = false;  // Receiver detected loss or a stale link.
};
