#include <ArduinoEigenDense.h>

int runConductorTests();

// Run once on boot. No radio, sensor or motor hardware required.
void setup() {
    Serial.begin(115200);
    delay(1500);
    Serial.printf("Conductor test failures: %d\n", runConductorTests());
}

void loop() {}
