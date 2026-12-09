#pragma once

#include <Arduino.h>
#include <functional>
#include "driver/twai.h"
#include "can_protocol.h"

typedef std::function<void(const CanFrame &frame)> CanRawFrameCallback;
typedef std::function<void(CanBusState newState, CanBusState oldState)> CanStateChangeCallback;

class HondaCan {
public:
    HondaCan(int rxPin = 4,
             int txPin = 5,
             CanBitrate bitrate = CanBitrate::KBPS_500,
             CanMode mode = CanMode::LISTEN_ONLY);
    ~HondaCan();

    HondaCan(const HondaCan &) = delete;
    HondaCan &operator=(const HondaCan &) = delete;

    bool begin();
    bool begin(CanBitrate bitrate, CanMode mode);
    void end();
    void update();

    bool sendFrame(uint32_t id,
                   const uint8_t *data,
                   uint8_t dlc,
                   bool extd = false,
                   bool rtr = false,
                   uint32_t timeoutMs = 10,
                   bool singleShot = false);
    bool sendFrame(const CanFrame &frame, uint32_t timeoutMs = 10, bool singleShot = false);

    bool setBitrate(CanBitrate bitrate);
    bool setMode(CanMode mode);
    bool initiateRecovery();
    void setRecoveryInterval(uint32_t intervalMs) { _recoveryIntervalMs = intervalMs; }

    CanBusState getState() const { return _state; }
    CanBitrate getBitrate() const { return _bitrate; }
    CanMode getMode() const { return _mode; }
    bool isRunning() const { return _driverInstalled && _state == CanBusState::RUNNING; }

    uint32_t getRxCount() const { return _rxCount; }
    uint32_t getTxCount() const { return _txCount; }
    uint32_t getTxFailedCount() const { return _txFailedCount; }
    uint32_t getRxMissedCount() const { return _rxMissedCount; }
    uint32_t getBusErrorCount() const { return _busErrorCount; }
    uint32_t getTxErrorCounter() const { return _txErrorCounter; }
    uint32_t getRxErrorCounter() const { return _rxErrorCounter; }
    uint32_t getRecoveryCount() const { return _recoveryCount; }

    void onRawFrame(CanRawFrameCallback cb) { _onRawFrameCb = cb; }
    void onStateChange(CanStateChangeCallback cb) { _onStateChangeCb = cb; }

    static const char *stateToString(CanBusState state);
    static void packetFromFrame(const CanFrame &frame,
                                CanBusState state,
                                CanMode mode,
                                uint32_t seq,
                                CanPacket &outPacket);
    static bool frameFromPacket(const CanPacket &packet, CanFrame &outFrame);

private:
    static constexpr uint8_t kMaxFramesPerUpdate = 32;
    static constexpr uint32_t kStatusPollIntervalMs = 250;

    void setState(CanBusState newState);
    bool getTimingConfig(CanBitrate bitrate, twai_timing_config_t &outConfig) const;
    void handleAlerts();
    void pollStatusAndRecover();
    void drainRxQueue();

    int _rxPin;
    int _txPin;
    CanBitrate _bitrate;
    CanMode _mode;
    CanBusState _state;
    bool _driverInstalled;

    uint32_t _recoveryIntervalMs;
    uint32_t _lastRecoveryAttemptMs;
    uint32_t _lastStatusPollMs;

    uint32_t _rxCount;
    uint32_t _txCount;
    uint32_t _txFailedCount;
    uint32_t _rxMissedCount;
    uint32_t _busErrorCount;
    uint32_t _txErrorCounter;
    uint32_t _rxErrorCounter;
    uint32_t _recoveryCount;

    CanRawFrameCallback _onRawFrameCb;
    CanStateChangeCallback _onStateChangeCb;
};
