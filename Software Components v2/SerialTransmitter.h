#pragma once

#include <Arduino.h>
#include <ArduinoEigenDense.h>
#include <ArduinoJson.h>
#include <cmath>
#include <type_traits>

// Collect named fields for one tagged JSON frame. Repacking a label replaces it.
class SerialTransmitter {
public:
    explicit SerialTransmitter(Print& output);

    // Preserve the original numeric encoding for single characters.
    void packData(const char* label, char value) {
        packet_[label] = static_cast<int>(value);
    }

    // Keep native scalar types until transmission. Invalid readings become null.
    template <typename T>
    void packData(const char* label, T value) {
        if constexpr (std::is_floating_point_v<T>) {
            if (!std::isfinite(value)) {
                packNull(label);
                return;
            }
        }
        packet_[label] = value;
    }

    // Mark an unavailable measurement explicitly.
    void packNull(const char* label);

    // Store a complete XYZ vector or WXYZ quaternion, or null if invalid.
    void packVector3(const char* label, const Eigen::Vector3f& value);
    void packQuaternion(const char* label, const Eigen::Quaternionf& value);

    // Consume the packet even on failure. True means Print accepted every byte.
    bool sendPacket(uint32_t timestamp_us);

    // Discard unsent fields.
    void clearPacket();

private:
    // MATLAB accepts one JSON line of up to 2048 bytes, excluding the tags.
    static constexpr size_t maxJsonBytes = 2048;
    static constexpr char beginFrame[] = "<begin_data_packet>\n";
    static constexpr char endFrame[] = "\n<end_data_packet>\n";

    Print& output_;
    JsonDocument packet_;
    char frame_[sizeof(beginFrame) - 1 + maxJsonBytes + sizeof(endFrame) - 1];
};
