#include "SerialTransmitter.h"

#include <cmath>

namespace {
constexpr char beginFrame[] = "<begin_data_packet>\n{";
constexpr char endFrame[] = "}\n<end_data_packet>\n";
}

// Reserve room for the usual IMU frame. Reuse this allocation after each send.
SerialTransmitter::SerialTransmitter(Print& output) : output_(output) {
    frame_.reserve(576);
    frame_ = beginFrame;
}

void SerialTransmitter::packData(const char* label, bool value) {
    appendField(label, value ? "true" : "false");
}

// JSON has no representation for an invalid floating-point number.
void SerialTransmitter::packData(const char* label, double value) {
    if (!std::isfinite(value)) {
        packNull(label);
        return;
    }
    char number[32];
    snprintf(number, sizeof(number), "%.6g", value);
    appendField(label, number);
}

void SerialTransmitter::packData(const char* label, const char* value) {
    appendField(label, quoted(value));
}

void SerialTransmitter::packNull(const char* label) {
    appendField(label, "null");
}

void SerialTransmitter::packVector3(const char* label, const Eigen::Vector3f& value) {
    appendField(label, numbers(value.data(), 3));
}

// Eigen stores coefficients as XYZW. The wire format is explicitly WXYZ.
void SerialTransmitter::packQuaternion(const char* label, const Eigen::Quaternionf& value) {
    const float components[] = {value.w(), value.x(), value.y(), value.z()};
    appendField(label, numbers(components, 4));
}

// Write one complete frame so text messages cannot split its JSON payload.
void SerialTransmitter::sendPacket(uint32_t timestamp_us) {
    packData("t_us", timestamp_us);
    if (valid_ && frame_.concat(endFrame)) {
        output_.write(reinterpret_cast<const uint8_t*>(frame_.c_str()), frame_.length());
    }
    frame_ = beginFrame;
    valid_ = true;
}

void SerialTransmitter::appendField(const char* label, const String& jsonValue) {
    const String key = quoted(label);
    valid_ = valid_ && label != nullptr && key.length() > 0 && jsonValue.length() > 0
        && (frame_.length() == sizeof(beginFrame) - 1 || frame_.concat(','))
        && frame_.concat(key) && frame_.concat(':') && frame_.concat(jsonValue);
}

// Escape quotes, backslashes and control bytes to keep the JSON on one line.
String SerialTransmitter::quoted(const char* text) {
    if (text == nullptr) {
        return "null";
    }
    String value = "\"";
    for (; *text != '\0'; ++text) {
        const unsigned char byte = static_cast<unsigned char>(*text);
        if (byte < 0x20) {
            char escape[7];
            snprintf(escape, sizeof(escape), "\\u%04x", static_cast<unsigned>(byte));
            if (!value.concat(escape)) return String();
        } else {
            if ((*text == '\\' || *text == '"') && !value.concat('\\')) return String();
            if (!value.concat(*text)) return String();
        }
    }
    if (!value.concat('"')) return String();
    return value;
}

// Mark the whole vector unavailable if one component is invalid.
String SerialTransmitter::numbers(const float* values, size_t count) {
    String array = "[";
    for (size_t i = 0; i < count; ++i) {
        if (!std::isfinite(values[i])) return "null";
        char number[32];
        snprintf(number, sizeof(number), i == 0 ? "%.6g" : ",%.6g", values[i]);
        if (!array.concat(number)) return String();
    }
    if (!array.concat(']')) return String();
    return array;
}
