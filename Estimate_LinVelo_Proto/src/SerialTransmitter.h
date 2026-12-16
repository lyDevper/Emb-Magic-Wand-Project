#pragma once

#include <Arduino.h>
#include <ArduinoEigenDense.h>
#include <type_traits>

// Buffers one compact JSON object and writes it as a tagged serial frame.
class SerialTransmitter {
public:
    explicit SerialTransmitter(Print& output);

    template <typename T>
    typename std::enable_if<std::is_integral<T>::value>::type
    packData(const char* label, T value) {
        // Promote char values so String formats them as numbers.
        appendField(label, String(+value));
    }

    void packData(const char* label, bool value);
    void packData(const char* label, double value);
    void packData(const char* label, const char* value);
    void packNull(const char* label);
    void packVector3(const char* label, const Eigen::Vector3f& value);
    void packQuaternion(const char* label, const Eigen::Quaternionf& value);
    void sendPacket(uint32_t timestamp_us);

private:
    void appendField(const char* label, const String& jsonValue);
    static String quoted(const char* text);
    static String numbers(const float* values, size_t count);

    Print& output_;
    String frame_;
    bool valid_ = true;
};
