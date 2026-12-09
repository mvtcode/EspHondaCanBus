#include <Arduino.h>
#include <EspHondaCanBus.h>

EspNowCanService espNow;

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("CAN Dashboard Receiver (ESP-NOW Channel 2)");

    espNow.onPacket([](const CanPacket &pkt) {
        if (pkt.type == static_cast<uint8_t>(CanPacketType::RAW_CAN_FRAME)) {
            Serial.printf("[RAW #%lu] ID=0x%03lX [%s] DLC=%u DATA=",
                          (unsigned long)pkt.seq,
                          (unsigned long)pkt.canId,
                          (pkt.flags & CAN_FLAG_EXTD) ? "EXT" : "STD",
                          pkt.dlc);
            for (uint8_t i = 0; i < pkt.dlc && i < CAN_MAX_DLC; i++) {
                Serial.printf("%02X ", pkt.data[i]);
            }
            Serial.println();
        } else if (pkt.type == static_cast<uint8_t>(CanPacketType::HEARTBEAT_STATUS)) {
            Serial.printf("[HEARTBEAT] State=%s Bitrate=%lu RX=%lu\n",
                          HondaCan::stateToString(static_cast<CanBusState>(pkt.busState)),
                          (unsigned long)pkt.canId,
                          (unsigned long)pkt.seq);
        }
    });

    if (!espNow.begin(nullptr, CAN_ESPNOW_DEFAULT_CHANNEL)) {
        Serial.println("ESP-NOW receiver init failed!");
    }
}

void loop() {
    espNow.update();
    vTaskDelay(pdMS_TO_TICKS(1));
}
