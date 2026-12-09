#include <Arduino.h>
#include <EspHondaCanBus.h>

#define PIN_CAN_RX 4
#define PIN_CAN_TX 5

HondaCan canBus(PIN_CAN_RX, PIN_CAN_TX, CanBitrate::KBPS_500, CanMode::LISTEN_ONLY);

void setup() {
    setCpuFrequencyMhz(80);
    Serial.begin(115200);
    delay(1000);
    Serial.println("ESP32-C3 + SN65HVD230 CAN Bus Hardware Sniffer Test");

    canBus.onStateChange([](CanBusState newState, CanBusState oldState) {
        Serial.printf("[CAN STATE] %s -> %s\n",
                      HondaCan::stateToString(oldState),
                      HondaCan::stateToString(newState));
    });

    canBus.onRawFrame([](const CanFrame &frame) {
        Serial.printf("[%lu] ID=0x%03lX [%s] DLC=%u DATA=",
                      (unsigned long)frame.timestampMs,
                      (unsigned long)frame.id,
                      frame.extd ? "EXT" : "STD",
                      frame.dlc);
        for (uint8_t i = 0; i < frame.dlc; i++) {
            Serial.printf("%02X ", frame.data[i]);
        }
        Serial.println();
    });

    if (!canBus.begin()) {
        Serial.println("Failed to initialize TWAI CAN driver!");
    }
}

void loop() {
    canBus.update();
    vTaskDelay(pdMS_TO_TICKS(1));
}
