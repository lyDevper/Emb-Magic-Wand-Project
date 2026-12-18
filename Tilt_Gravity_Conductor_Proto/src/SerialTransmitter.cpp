#include "SerialTransmitter.h"

#include <cstring>

SerialTransmitter::SerialTransmitter(Print& output) : output_(output) {}

void SerialTransmitter::packNull(const char* label) {
    packet_[label] = nullptr;
}

void SerialTransmitter::packVector3(const char* label, const Eigen::Vector3f& value) {
    if (!value.allFinite()) {
        packNull(label);
        return;
    }

    JsonArray components = packet_[label].to<JsonArray>();
    components.add(value.x());
    components.add(value.y());
    components.add(value.z());
}

void SerialTransmitter::packQuaternion(const char* label, const Eigen::Quaternionf& value) {
    if (!value.coeffs().allFinite()) {
        packNull(label);
        return;
    }

    // Eigen stores XYZW internally. MATLAB reads WXYZ.
    JsonArray components = packet_[label].to<JsonArray>();
    components.add(value.w());
    components.add(value.x());
    components.add(value.y());
    components.add(value.z());
}

bool SerialTransmitter::sendPacket(uint32_t timestamp_us) {
    packet_["t_us"] = timestamp_us;

    // Reject incomplete documents and oversized lines before writing any bytes.
    const size_t jsonBytes = measureJson(packet_);
    if (packet_.overflowed() || jsonBytes > maxJsonBytes) {
        clearPacket();
        return false;
    }

    // Assemble one contiguous frame. Print::write takes a length, so omit terminators.
    constexpr size_t prefixBytes = sizeof(beginFrame) - 1;
    constexpr size_t suffixBytes = sizeof(endFrame) - 1;
    std::memcpy(frame_, beginFrame, prefixBytes);
    const size_t written = serializeJson(packet_, frame_ + prefixBytes, jsonBytes);
    clearPacket();
    if (written != jsonBytes) {
        return false;
    }

    std::memcpy(frame_ + prefixBytes + jsonBytes, endFrame, suffixBytes);
    const size_t frameBytes = prefixBytes + jsonBytes + suffixBytes;
    return output_.write(reinterpret_cast<const uint8_t*>(frame_), frameBytes) == frameBytes;
}

void SerialTransmitter::clearPacket() {
    packet_.clear();
}
