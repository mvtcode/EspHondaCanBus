#include <Arduino.h>
#include <EspHondaCanBus.h>

#define PIN_CAN_RX 4
#define PIN_CAN_TX 5

HondaCan canBus(PIN_CAN_RX, PIN_CAN_TX, CanBitrate::KBPS_500, CanMode::LISTEN_ONLY);
EspNowCanService espNow;

static uint32_t s_seq = 0;
static uint32_t s_lastHeartbeatMs = 0;

void setup() {
    setCpuFrequencyMhz(80);
    Serial.begin(115200);
    delay(1000);
    Serial.println("CAN Reader Gateway (ESP-NOW RAW Broadcaster - Channel 2)");

    if (!espNow.begin(nullptr, CAN_ESPNOW_DEFAULT_CHANNEL)) {
        Serial.println("ESP-NOW init failed!");
    }

    espNow.onPacket([](const CanPacket &pkt) {
        if (pkt.type == static_cast<uint8_t>(CanPacketType::SEND_RAW_CAN)) {
            CanFrame txFrame = {};
            if (HondaCan::frameFromPacket(pkt, txFrame)) {
                bool ok = canBus.sendFrame(txFrame);
                CanPacket ack = pkt;
                ack.type = static_cast<uint8_t>(CanPacketType::CMD_ACK);
                ack.busState = static_cast<uint8_t>(canBus.getState());
                ack.dlc = ok ? 1 : 0;
                ack.timestampMs = millis();
                espNow.sendPacket(ack);
            }
        }
    });

    canBus.onRawFrame([](const CanFrame &frame) {
        CanPacket pkt = {};
        HondaCan::packetFromFrame(frame, canBus.getState(), canBus.getMode(), ++s_seq, pkt);
        espNow.sendPacket(pkt);
    });

    if (!canBus.begin()) {
        Serial.println("TWAI init failed!");
    }
}

void loop() {
    canBus.update();
    espNow.update();

    uint32_t now = millis();
    if (now - s_lastHeartbeatMs >= 500) {
        s_lastHeartbeatMs = now;
        espNow.sendHeartbeat(canBus.getState(), canBus.getBitrate(), canBus.getMode(), canBus.getRxCount());
    }

    vTaskDelay(pdMS_TO_TICKS(1));
}
