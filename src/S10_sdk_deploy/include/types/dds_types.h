#pragma once

#include "protocol_types.h"

namespace dds {
    typedef struct {
        uint16_t voltage;
        int16_t  current;
        uint16_t remaining_capacity;
        uint16_t nominal_capacity;
        uint16_t cycles;
        uint16_t production_date;
        uint16_t balanced_low;
        uint16_t balanced_high;
        uint16_t protected_state;

        uint8_t software_version;
        uint8_t battery_level;
        uint8_t mos_state;
        uint8_t battery_quantity;
        uint8_t battery_ntc;

        float battery_temperature[4];
    } BatteryInfo_dds;

    typedef struct {
        float pos, vel, tor, kp, kd;
        float motor_temperature, driver_temperature;
        uint16_t status_word, control_word, data_id;
    } JointData_dds;

    struct ImuData_dds {
        float roll, pitch, yaw;
        float omega_x, omega_y, omega_z;
        float acc_x, acc_y, acc_z;
        uint32_t timestamp;
    };

    enum CommandIndex {
        kIndexDisable = 1,
        kIndexEnable = 2,
        kIndexCalibration = 3,
        kIndexMotorControl = 4,
        kIndexMotorReset = 5,
        kIndexSetHome = 6,
        kIndexSetGear = 7,
        kIndexSetID = 8,
        kIndexSetCanTimeout = 9,
        kIndexSetBandwidth = 10,
        kIndexSetLimitCurrent = 11,
        kIndexSetUnderVoltage = 12,
        kIndexSetOverVoltage = 13,
        kIndexSetMotorTemperature = 14,
        kIndexSetDriverTemperature = 15,
        kIndexSaveConfig = 16,
        kIndexErrorReset = 17,
        kIndexWriteAppBackStart = 18,
        kIndexWriteAppBack = 19,
        kIndexCheckAppBack = 20,
        kIndexDfuStart = 21,
        kIndexGetVersion = 22,
        kIndexGetStatusWord = 23,
        kIndexGetConfig = 24,
        kIndexOutEncoderCalibration = 25,
        kIndexGetOutEncoder = 26,
        kIndexCalibReport = 31
    };
}
