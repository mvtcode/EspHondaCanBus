#pragma once

#include <Arduino.h>
#include <atomic>
#include <esp_now.h>
#include <WiFi.h>
#include <functional>
#include <esp_idf_version.h>
#include "can_protocol.h"

typedef std::function<void(const CanPacket &packet)> EspNowCanPacketCallback;

class EspNowCanService {
public:
    EspNowCanService();
    ~EspNowCanService();

    EspNowCanService(const EspNowCanService &) = delete;
    EspNowCanService &operator=(const EspNowCanService &) = delete;

    // Mặc định khóa kênh ESP-NOW Channel 2 và hạ TX power xuống 11 dBm để ESP32-C3 chạy mát
    bool begin(const uint8_t *peerMac = nullptr,
               uint8_t channel = CAN_ESPNOW_DEFAULT_CHANNEL,
               wifi_power_t txPower = WIFI_POWER_11dBm);
    void end();

    bool setTxPower(wifi_power_t txPower);
    wifi_power_t getTxPower() const { return _txPower; }

    // Xử lý queue RX an toàn trong ngữ cảnh loop()/task chính để gọi callback onPacket()
    void update();

    bool sendPacket(const CanPacket &packet);
    bool sendHeartbeat(CanBusState busState,
                       CanBitrate bitrate,
                       CanMode mode,
                       uint32_t totalFrames);
    bool sendRaw(const uint8_t *data, size_t length);

    bool receivePacket(CanPacket &outPacket, TickType_t waitTicks = 0);
    void onPacket(EspNowCanPacketCallback cb) { _onPacketCb = cb; }

    uint8_t getChannel() const { return _channel; }
    bool isInitialized() const { return _isInitialized; }
    bool isConnected(uint32_t timeoutMs = 2000) const;

    uint32_t getPacketsSent() const { return _packetsSent.load(); }
    uint32_t getPacketsFailed() const { return _packetsFailed.load(); }
    uint32_t getPacketsReceived() const { return _packetsReceived.load(); }
    uint32_t getPacketsDropped() const { return _packetsDropped.load(); }

private:
    static constexpr size_t kRxQueueLength = 32;
    static constexpr uint8_t kMaxRxDispatchPerUpdate = 32;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    static void onDataSentStatic(const esp_now_send_info_t *info, esp_now_send_status_t status);
    static void onDataRecvStatic(const esp_now_recv_info_t *info, const uint8_t *data, int len);
#else
    static void onDataSentStatic(const uint8_t *mac, esp_now_send_status_t status);
    static void onDataRecvStatic(const uint8_t *mac, const uint8_t *data, int len);
#endif
    static void enqueueReceivedData(const uint8_t *data, int len);

    static EspNowCanService *s_instance;

    uint8_t _peerAddress[6];
    uint8_t _channel;
    wifi_power_t _txPower;
    bool _isInitialized;

    QueueHandle_t _rxPacketQueue;
    EspNowCanPacketCallback _onPacketCb;

    std::atomic<uint32_t> _packetsSent;
    std::atomic<uint32_t> _packetsFailed;
    std::atomic<uint32_t> _packetsReceived;
    std::atomic<uint32_t> _packetsDropped;
    std::atomic<uint32_t> _lastRxTime;
};
