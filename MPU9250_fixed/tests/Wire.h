#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

using byte = uint8_t;
constexpr float PI = 3.14159265358979323846f;
constexpr float DEG_TO_RAD = PI / 180.0f;
constexpr int HEX = 16;

extern uint32_t testMicros;
inline uint32_t micros() { return testMicros; }
inline void delay(unsigned long milliseconds) { testMicros += milliseconds * 1000U; }

struct SerialStub {
    template <typename... Args> void print(Args...) {}
    template <typename... Args> void println(Args...) {}
};
extern SerialStub Serial;

// Simulate register selection, sequential reads, and incomplete sensor bursts.
class TwoWire {
public:
    std::array<std::array<uint8_t, 256>, 128> registers{};
    bool shortAccelRead = false;

    void beginTransmission(uint8_t address) {
        txAddress = address;
        registerSelected = false;
    }

    void write(uint8_t value) {
        if (!registerSelected) {
            registerAddress = value;
            registerSelected = true;
        } else {
            registers[txAddress][registerAddress] = value;
        }
    }

    uint8_t endTransmission(bool = true) { return 0; }

    size_t requestFrom(uint8_t address, size_t count) {
        rxAddress = address;
        readIndex = 0;
        readCount = count;
        if (shortAccelRead && address == 0x68 && registerAddress == 0x3b) {
            readCount = count - 1;
        }
        return readCount;
    }

    int available() const { return readCount - readIndex; }
    int read() { return registers[rxAddress][registerAddress + readIndex++]; }

private:
    uint8_t txAddress = 0;
    uint8_t rxAddress = 0;
    uint8_t registerAddress = 0;
    bool registerSelected = false;
    size_t readIndex = 0;
    size_t readCount = 0;
};
extern TwoWire Wire;
