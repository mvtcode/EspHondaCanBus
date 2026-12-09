#include "espnow_can_service.h"
#include <esp_wifi.h>

EspNowCanService *EspNowCanService::s_instance = nullptr;

EspNowCanService::EspNowCanService()
    : _channel(CAN_ESPNOW_DEFAULT_CHANNEL),
      _txPower(WIFI_POWER_11dBm),
      _isInitialized(false),
      _rxPacketQueue(nullptr),
      _onPacketCb(nullptr),
      _packetsSent(0),
      _packetsFailed(0),
      _packetsReceived(0),
      _packetsDropped(0),
      _lastRxTime(0) {
    memset(_peerAddress, 0xFF, 6);
    s_instance = this;
}

EspNowCanService::~EspNowCanService() {
    end();
    if (s_instance == this) {
        s_instance = nullptr;
    }
}

bool EspNowCanService::begin(const uint8_t *peerMac, uint8_t channel, wifi_power_t txPower) {
    end();

    _channel = (channel >= 1 && channel <= 13) ? channel : CAN_ESPNOW_DEFAULT_CHANNEL;
    _txPower = txPower;
    if (peerMac != nullptr) {
        memcpy(_peerAddress, peerMac, 6);
    } else {
        memset(_peerAddress, 0xFF, 6);
    }

    _rxPacketQueue = xQueueCreate(kRxQueueLength, sizeof(CanPacket));
    if (_rxPacketQueue == nullptr) {
        end();
        return false;
    }

    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, true);

    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_max_tx_power(static_cast<int8_t>(_txPower));

    // Khóa kênh WiFi (mặc định Channel 2) để 2 node CAN luôn đồng bộ và tách khỏi K-Line (Channel 1)
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(_channel, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    if (esp_now_init() != ESP_OK) {
        end();
        return false;
    }

    esp_now_register_send_cb(onDataSentStatic);
    esp_now_register_recv_cb(onDataRecvStatic);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, _peerAddress, 6);
    peerInfo.channel = _channel;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        end();
        return false;
    }

    _isInitialized = true;
    s_instance = this;
    return true;
}

bool EspNowCanService::setTxPower(wifi_power_t txPower) {
    _txPower = txPower;
    if (!_isInitialized) {
        return true;
    }
    return (esp_wifi_set_max_tx_power(static_cast<int8_t>(_txPower)) == ESP_OK);
}

void EspNowCanService::end() {
    if (_isInitialized) {
        esp_now_deinit();
        WiFi.mode(WIFI_OFF);
        _isInitialized = false;
    }
    if (_rxPacketQueue != nullptr) {
        vQueueDelete(_rxPacketQueue);
        _rxPacketQueue = nullptr;
    }
}

void EspNowCanService::update() {
    if (!_isInitialized || _rxPacketQueue == nullptr || !_onPacketCb) {
        return;
    }

    CanPacket packet = {};
    uint8_t processed = 0;
    while (processed < kMaxRxDispatchPerUpdate &&
           xQueueReceive(_rxPacketQueue, &packet, 0) == pdTRUE) {
        processed++;
        _onPacketCb(packet);
    }
}

bool EspNowCanService::sendPacket(const CanPacket &packet) {
    if (!_isInitialized) {
        return false;
    }

    esp_err_t result = esp_now_send(
        _peerAddress,
        reinterpret_cast<const uint8_t *>(&packet),
        sizeof(CanPacket)
    );
    if (result == ESP_OK) {
        _packetsSent++;
        return true;
    }

    _packetsFailed++;
    return false;
}

bool EspNowCanService::sendHeartbeat(CanBusState busState,
                                     CanBitrate bitrate,
                                     CanMode mode,
                                     uint32_t totalFrames) {
    CanPacket heartbeat = {};
    heartbeat.magic = CAN_PACKET_MAGIC;
    heartbeat.type = static_cast<uint8_t>(CanPacketType::HEARTBEAT_STATUS);
    heartbeat.busState = static_cast<uint8_t>(busState);
    heartbeat.flags = (mode == CanMode::LISTEN_ONLY) ? CAN_FLAG_LISTEN : 0;
    heartbeat.canId = static_cast<uint32_t>(bitrate);
    heartbeat.dlc = 0;
    heartbeat.seq = totalFrames;
    heartbeat.timestampMs = millis();
    return sendPacket(heartbeat);
}

bool EspNowCanService::sendRaw(const uint8_t *data, size_t length) {
    if (!_isInitialized || data == nullptr || length == 0 || length > 250) {
        return false;
    }

    esp_err_t result = esp_now_send(_peerAddress, data, length);
    if (result == ESP_OK) {
        _packetsSent++;
        return true;
    }

    _packetsFailed++;
    return false;
}

bool EspNowCanService::receivePacket(CanPacket &outPacket, TickType_t waitTicks) {
    if (_rxPacketQueue == nullptr) {
        return false;
    }
    return (xQueueReceive(_rxPacketQueue, &outPacket, waitTicks) == pdTRUE);
}

bool EspNowCanService::isConnected(uint32_t timeoutMs) const {
    uint32_t lastRx = _lastRxTime.load();
    if (!_isInitialized || lastRx == 0) {
        return false;
    }
    return (millis() - lastRx < timeoutMs);
}

void EspNowCanService::enqueueReceivedData(const uint8_t *data, int len) {
    if (s_instance == nullptr || data == nullptr || len < 4) {
        return;
    }
    if (data[0] != CAN_PACKET_MAGIC) {
        return;
    }

    s_instance->_packetsReceived++;
    s_instance->_lastRxTime = millis();

    if (s_instance->_rxPacketQueue != nullptr) {
        CanPacket packet = {};
        size_t copyLen = (len > static_cast<int>(sizeof(CanPacket)))
                             ? sizeof(CanPacket)
                             : static_cast<size_t>(len);
        memcpy(&packet, data, copyLen);

        if (xQueueSend(s_instance->_rxPacketQueue, &packet, 0) != pdTRUE) {
            s_instance->_packetsDropped++;
        }
    }
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void EspNowCanService::onDataSentStatic(const esp_now_send_info_t *info, esp_now_send_status_t status) {
    (void)info;
    if (s_instance != nullptr && status != ESP_NOW_SEND_SUCCESS) {
        s_instance->_packetsFailed++;
    }
}

void EspNowCanService::onDataRecvStatic(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    (void)info;
    enqueueReceivedData(data, len);
}
#else
void EspNowCanService::onDataSentStatic(const uint8_t *mac, esp_now_send_status_t status) {
    (void)mac;
    if (s_instance != nullptr && status != ESP_NOW_SEND_SUCCESS) {
        s_instance->_packetsFailed++;
    }
}

void EspNowCanService::onDataRecvStatic(const uint8_t *mac, const uint8_t *data, int len) {
    (void)mac;
    enqueueReceivedData(data, len);
}
#endif
