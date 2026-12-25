#include <Arduino.h>

void taskA(void *parameter) {
    while (true) {

        Serial.printf(
            "Task A running on Core %d\n",
            xPortGetCoreID()
        );

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void taskB(void *parameter) {
    while (true) {

        Serial.printf(
            "Task B running on Core %d\n",
            xPortGetCoreID()
        );

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void setup() {
    Serial.begin(115200);

    xTaskCreatePinnedToCore(
        taskA,
        "Task A",
        4096,
        NULL,
        3,
        NULL,
        0
    );

    xTaskCreatePinnedToCore(
        taskB,
        "Task B",
        4096,
        NULL,
        1,
        NULL,
        1
    );
}

void loop() {
    vTaskDelete(NULL);
}