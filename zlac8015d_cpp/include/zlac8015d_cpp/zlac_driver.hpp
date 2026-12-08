#pragma once
#include <modbus/modbus.h>
#include <string>
#include <cstdint>

class ZLACDriver {
public:
    ZLACDriver(const std::string& port, int baud, int slave_id);
    ~ZLACDriver();

    bool connect();

    // ===== Control =====
    bool setMode(int mode);
    bool enableMotor();
    bool disableMotor();
    bool clearAlarm();

    bool setAccelTime(int left_ms, int right_ms);
    bool setDecelTime(int left_ms, int right_ms);

    bool setRPM(int left, int right);

    // ===== Feedback =====
    bool getRPM(float &left, float &right);
    bool getWheelsTick(int32_t &left, int32_t &right);

private:
    modbus_t* ctx_;
    int slave_id_;
    bool connected_ = false;

    uint16_t int16ToRegister(int value);
};