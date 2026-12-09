#include "honda_can.h"

HondaCan::HondaCan(int rxPin, int txPin, CanBitrate bitrate, CanMode mode)
    : _rxPin(rxPin),
      _txPin(txPin),
      _bitrate(bitrate),
      _mode(mode),
      _state(CanBusState::STOPPED),
      _driverInstalled(false),
      _recoveryIntervalMs(2000),
      _lastRecoveryAttemptMs(0),
      _lastStatusPollMs(0),
      _rxCount(0),
      _txCount(0),
      _txFailedCount(0),
      _rxMissedCount(0),
      _busErrorCount(0),
      _txErrorCounter(0),
      _rxErrorCounter(0),
      _recoveryCount(0),
      _onRawFrameCb(nullptr),
      _onStateChangeCb(nullptr) {
}

HondaCan::~HondaCan() {
    end();
}

bool HondaCan::begin() {
    return begin(_bitrate, _mode);
}

bool HondaCan::begin(CanBitrate bitrate, CanMode mode) {
    end();

    _bitrate = bitrate;
    _mode = mode;

    twai_timing_config_t tConfig = {};
    if (!getTimingConfig(_bitrate, tConfig)) {
        setState(CanBusState::ERROR);
        return false;
    }

    twai_mode_t twaiMode = (_mode == CanMode::NORMAL) ? TWAI_MODE_NORMAL : TWAI_MODE_LISTEN_ONLY;
    twai_general_config_t gConfig = TWAI_GENERAL_CONFIG_DEFAULT(
        static_cast<gpio_num_t>(_txPin),
        static_cast<gpio_num_t>(_rxPin),
        twaiMode
    );
    gConfig.tx_queue_len = 8;
    gConfig.rx_queue_len = 32;
    // Chỉ bật các alert chuyển trạng thái để tránh bão ngắt (ISR storm) trên ESP32-C3 80MHz khi chân RX nổi/lỗi bus
    gConfig.alerts_enabled = TWAI_ALERT_ERR_PASS |
                             TWAI_ALERT_BUS_OFF |
                             TWAI_ALERT_BUS_RECOVERED |
                             TWAI_ALERT_RECOVERY_IN_PROGRESS |
                             TWAI_ALERT_RX_QUEUE_FULL |
                             TWAI_ALERT_RX_FIFO_OVERRUN;

    twai_filter_config_t fConfig = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&gConfig, &tConfig, &fConfig) != ESP_OK) {
        setState(CanBusState::ERROR);
        return false;
    }

    // Kéo nhẹ nội bộ chân RX lên mức Recessive (HIGH) khi chưa cắm SN65HVD230
    gpio_set_pull_mode(static_cast<gpio_num_t>(_rxPin), GPIO_PULLUP_ONLY);

    if (twai_start() != ESP_OK) {
        twai_driver_uninstall();
        setState(CanBusState::ERROR);
        return false;
    }

    _driverInstalled = true;
    _lastRecoveryAttemptMs = 0;
    _lastStatusPollMs = millis();
    setState(CanBusState::RUNNING);
    return true;
}

void HondaCan::end() {
    if (_driverInstalled) {
        twai_status_info_t status = {};
        if (twai_get_status_info(&status) == ESP_OK) {
            if (status.state == TWAI_STATE_RUNNING) {
                twai_stop();
            }
        }
        twai_driver_uninstall();
        _driverInstalled = false;
    }
    setState(CanBusState::STOPPED);
}

void HondaCan::update() {
    if (!_driverInstalled) {
        return;
    }

    handleAlerts();
    pollStatusAndRecover();
    drainRxQueue();
}

bool HondaCan::sendFrame(uint32_t id,
                         const uint8_t *data,
                         uint8_t dlc,
                         bool extd,
                         bool rtr,
                         uint32_t timeoutMs,
                         bool singleShot) {
    if (!_driverInstalled || _mode != CanMode::NORMAL || _state != CanBusState::RUNNING) {
        return false;
    }
    if (dlc > CAN_MAX_DLC || (dlc > 0 && !rtr && data == nullptr)) {
        return false;
    }

    twai_message_t txMsg = {};
    txMsg.identifier = extd ? (id & TWAI_EXTD_ID_MASK) : (id & TWAI_STD_ID_MASK);
    txMsg.extd = extd ? 1 : 0;
    txMsg.rtr = rtr ? 1 : 0;
    txMsg.ss = singleShot ? 1 : 0;
    txMsg.data_length_code = dlc;
    if (dlc > 0 && !rtr && data != nullptr) {
        memcpy(txMsg.data, data, dlc);
    }

    if (twai_transmit(&txMsg, pdMS_TO_TICKS(timeoutMs)) == ESP_OK) {
        _txCount++;
        return true;
    }
    return false;
}

bool HondaCan::sendFrame(const CanFrame &frame, uint32_t timeoutMs, bool singleShot) {
    return sendFrame(frame.id, frame.data, frame.dlc, frame.extd, frame.rtr, timeoutMs, singleShot);
}

bool HondaCan::setBitrate(CanBitrate bitrate) {
    if (bitrate == _bitrate && _driverInstalled) {
        return true;
    }
    return begin(bitrate, _mode);
}

bool HondaCan::setMode(CanMode mode) {
    if (mode == _mode && _driverInstalled) {
        return true;
    }
    return begin(_bitrate, mode);
}

bool HondaCan::initiateRecovery() {
    if (!_driverInstalled) {
        return false;
    }

    twai_status_info_t status = {};
    if (twai_get_status_info(&status) != ESP_OK) {
        return false;
    }

    if (status.state == TWAI_STATE_BUS_OFF) {
        if (twai_initiate_recovery() == ESP_OK) {
            _recoveryCount++;
            _lastRecoveryAttemptMs = millis();
            setState(CanBusState::RECOVERING);
            return true;
        }
        return false;
    }

    return begin(_bitrate, _mode);
}

const char *HondaCan::stateToString(CanBusState state) {
    switch (state) {
        case CanBusState::STOPPED:    return "STOPPED";
        case CanBusState::RUNNING:    return "RUNNING";
        case CanBusState::BUS_OFF:    return "BUS_OFF";
        case CanBusState::RECOVERING: return "RECOVERING";
        case CanBusState::ERROR:      return "ERROR";
        default:                      return "UNKNOWN";
    }
}

void HondaCan::packetFromFrame(const CanFrame &frame,
                               CanBusState state,
                               CanMode mode,
                               uint32_t seq,
                               CanPacket &outPacket) {
    memset(&outPacket, 0, sizeof(CanPacket));
    outPacket.magic = CAN_PACKET_MAGIC;
    outPacket.type = static_cast<uint8_t>(CanPacketType::RAW_CAN_FRAME);
    outPacket.busState = static_cast<uint8_t>(state);

    uint8_t flags = 0;
    if (frame.extd) flags |= CAN_FLAG_EXTD;
    if (frame.rtr) flags |= CAN_FLAG_RTR;
    if (mode == CanMode::LISTEN_ONLY) flags |= CAN_FLAG_LISTEN;
    outPacket.flags = flags;

    outPacket.canId = frame.id;
    outPacket.dlc = (frame.dlc > CAN_MAX_DLC) ? CAN_MAX_DLC : frame.dlc;
    if (outPacket.dlc > 0) {
        memcpy(outPacket.data, frame.data, outPacket.dlc);
    }
    outPacket.seq = seq;
    outPacket.timestampMs = frame.timestampMs;
}

bool HondaCan::frameFromPacket(const CanPacket &packet, CanFrame &outFrame) {
    if (packet.magic != CAN_PACKET_MAGIC || packet.dlc > CAN_MAX_DLC) {
        return false;
    }

    memset(&outFrame, 0, sizeof(CanFrame));
    outFrame.id = packet.canId;
    outFrame.dlc = packet.dlc;
    if (outFrame.dlc > 0) {
        memcpy(outFrame.data, packet.data, outFrame.dlc);
    }
    outFrame.extd = (packet.flags & CAN_FLAG_EXTD) != 0;
    outFrame.rtr = (packet.flags & CAN_FLAG_RTR) != 0;
    outFrame.timestampMs = packet.timestampMs;
    return true;
}

void HondaCan::setState(CanBusState newState) {
    if (_state != newState) {
        CanBusState oldState = _state;
        _state = newState;
        if (_onStateChangeCb) {
            _onStateChangeCb(newState, oldState);
        }
    }
}

bool HondaCan::getTimingConfig(CanBitrate bitrate, twai_timing_config_t &outConfig) const {
    switch (bitrate) {
        case CanBitrate::KBPS_125:
            outConfig = TWAI_TIMING_CONFIG_125KBITS();
            return true;
        case CanBitrate::KBPS_250:
            outConfig = TWAI_TIMING_CONFIG_250KBITS();
            return true;
        case CanBitrate::KBPS_500:
            outConfig = TWAI_TIMING_CONFIG_500KBITS();
            return true;
        case CanBitrate::KBPS_1000:
            outConfig = TWAI_TIMING_CONFIG_1MBITS();
            return true;
        default:
            return false;
    }
}

void HondaCan::handleAlerts() {
    uint32_t alerts = 0;
    if (twai_read_alerts(&alerts, 0) != ESP_OK) {
        return;
    }

    if (alerts & TWAI_ALERT_BUS_OFF) {
        _lastRecoveryAttemptMs = millis();
        setState(CanBusState::BUS_OFF);
    }
    if (alerts & TWAI_ALERT_RECOVERY_IN_PROGRESS) {
        setState(CanBusState::RECOVERING);
    }
    if (alerts & TWAI_ALERT_BUS_RECOVERED) {
        if (twai_start() == ESP_OK) {
            setState(CanBusState::RUNNING);
        } else {
            setState(CanBusState::ERROR);
        }
    }
}

void HondaCan::pollStatusAndRecover() {
    uint32_t now = millis();
    if (now - _lastStatusPollMs < kStatusPollIntervalMs &&
        _state != CanBusState::BUS_OFF &&
        _state != CanBusState::RECOVERING) {
        return;
    }
    _lastStatusPollMs = now;

    twai_status_info_t status = {};
    if (twai_get_status_info(&status) != ESP_OK) {
        return;
    }

    _txFailedCount = status.tx_failed_count;
    _rxMissedCount = status.rx_missed_count + status.rx_overrun_count;
    _busErrorCount = status.bus_error_count;
    _txErrorCounter = status.tx_error_counter;
    _rxErrorCounter = status.rx_error_counter;

    if (status.state == TWAI_STATE_BUS_OFF) {
        setState(CanBusState::BUS_OFF);
        if (now - _lastRecoveryAttemptMs >= _recoveryIntervalMs) {
            _lastRecoveryAttemptMs = now;
            if (twai_initiate_recovery() == ESP_OK) {
                _recoveryCount++;
                setState(CanBusState::RECOVERING);
            }
        }
    } else if (status.state == TWAI_STATE_RECOVERING) {
        setState(CanBusState::RECOVERING);
    } else if (status.state == TWAI_STATE_STOPPED && _state == CanBusState::RECOVERING) {
        // Phục hồi xong chuyển sang STOPPED -> khởi động lại TWAI để chạy tiếp
        if (twai_start() == ESP_OK) {
            setState(CanBusState::RUNNING);
        } else {
            setState(CanBusState::ERROR);
        }
    } else if (status.state == TWAI_STATE_RUNNING) {
        setState(CanBusState::RUNNING);
    }
}

void HondaCan::drainRxQueue() {
    twai_message_t rxMsg = {};
    uint8_t processed = 0;

    while (processed < kMaxFramesPerUpdate && twai_receive(&rxMsg, 0) == ESP_OK) {
        processed++;
        _rxCount++;

        CanFrame frame = {};
        frame.id = rxMsg.identifier;
        frame.dlc = (rxMsg.data_length_code > CAN_MAX_DLC) ? CAN_MAX_DLC : rxMsg.data_length_code;
        frame.extd = (rxMsg.extd != 0);
        frame.rtr = (rxMsg.rtr != 0);
        frame.timestampMs = millis();

        if (frame.dlc > 0 && !frame.rtr) {
            memcpy(frame.data, rxMsg.data, frame.dlc);
        }

        if (_onRawFrameCb) {
            _onRawFrameCb(frame);
        }
    }
}
