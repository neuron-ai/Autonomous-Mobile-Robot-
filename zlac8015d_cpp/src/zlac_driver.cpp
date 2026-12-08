#include "zlac8015d_cpp/zlac_driver.hpp"
#include <iostream>
#include <algorithm>
#include <errno.h>

ZLACDriver::ZLACDriver(const std::string& port, int baud, int slave_id)
{
    ctx_ = modbus_new_rtu(port.c_str(), baud, 'N', 8, 1);
    slave_id_ = slave_id;


}

ZLACDriver::~ZLACDriver()
{
    if (connected_) modbus_close(ctx_);
    if (ctx_) modbus_free(ctx_);
}

bool ZLACDriver::connect()
{
    if (!ctx_ || modbus_set_slave(ctx_, slave_id_) == -1 ||
        modbus_set_response_timeout(ctx_, 0, 30000) == -1 ||
        modbus_set_byte_timeout(ctx_, 0, 0) == -1) return false;
    if (connected_) {
        modbus_close(ctx_);
        connected_ = false;
    }

    if (modbus_connect(ctx_) == -1) {
        std::cerr << "Modbus failed: "
                  << modbus_strerror(errno) << std::endl;
        return false;
    }

    connected_ = true;
    std::cout << "Modbus Connected OK\n";
    return true;
}

uint16_t ZLACDriver::int16ToRegister(int value)
{
    return static_cast<uint16_t>(static_cast<int16_t>(value));
}

// ===== CONTROL =====

bool ZLACDriver::setMode(int mode)
{
    return connected_ && modbus_write_register(ctx_, 0x200D, mode) == 1;
}

bool ZLACDriver::enableMotor()
{
    return connected_ && modbus_write_register(ctx_, 0x200E, 0x08) == 1;
}

bool ZLACDriver::disableMotor()
{
    return connected_ && modbus_write_register(ctx_, 0x200E, 0x07) == 1;
}

bool ZLACDriver::clearAlarm()
{
    return connected_ && modbus_write_register(ctx_, 0x200E, 0x06) == 1;
}

bool ZLACDriver::setAccelTime(int left_ms, int right_ms)
{
    uint16_t regs[2] = {
        (uint16_t)std::clamp(left_ms, 0, 32767),
        (uint16_t)std::clamp(right_ms, 0, 32767)
    };

    return connected_ && modbus_write_registers(ctx_, 0x2080, 2, regs) == 2;
}

bool ZLACDriver::setDecelTime(int left_ms, int right_ms)
{
    uint16_t regs[2] = {
        (uint16_t)std::clamp(left_ms, 0, 32767),
        (uint16_t)std::clamp(right_ms, 0, 32767)
    };

    return connected_ && modbus_write_registers(ctx_, 0x2082, 2, regs) == 2;
}

bool ZLACDriver::setRPM(int left, int right)
{
    left  = std::clamp(left, -3000, 3000);
    right = std::clamp(right, -3000, 3000);

    uint16_t regs[2] = {
        int16ToRegister(left),
        int16ToRegister(right)
    };

    int rc = connected_ ? modbus_write_registers(ctx_, 0x2088, 2, regs) : -1;

    //std::cout << "SET RPM → " << left << "," << right
              //<< " rc=" << rc << std::endl;

    return rc == 2;
}

// ===== FEEDBACK =====

bool ZLACDriver::getRPM(float &left, float &right)
{
    uint16_t regs[2];

    int rc = connected_ ? modbus_read_registers(ctx_, 0x20AB, 2, regs) : -1;

    if (rc == 2) {
        left  = ((int16_t)regs[0]) / 10.0;
        right = ((int16_t)regs[1]) / 10.0;
        return true;
    }

    std::cout << "RPM read failed: "
              << modbus_strerror(errno) << std::endl;
    return false;
}

bool ZLACDriver::getWheelsTick(int32_t &left, int32_t &right)
{
    uint16_t regs[4];

    int rc = connected_ ? modbus_read_registers(ctx_, 0x20A7, 4, regs) : -1;

    if (rc == 4) {
        left  = (int32_t)(((uint32_t)regs[0] << 16) | regs[1]);
        right = (int32_t)(((uint32_t)regs[2] << 16) | regs[3]);
        return true;
    }

    std::cout << "Tick read failed: "
              << modbus_strerror(errno) << std::endl;
    return false;
}