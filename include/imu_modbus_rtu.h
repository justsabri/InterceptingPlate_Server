#pragma once
#include "data_struct.h"
#include <chrono>
#include <mutex>

class IMUModbusRTU {
public:
    // 断连判定超时：超过该时间未收到新的 0x10 写入（下位机周期上报）即判定断连。
    // 下位机默认上报周期 100ms，2s ≈ 20 个周期；如下位机上报周期更长，可调大此值。
    static constexpr int DISCONNECT_TIMEOUT_MS = 2000;

    void imu_start();
    void imu_update_data(const ModbusData& data);
    ImuData getData();
private:
    // 数据存储和线程安全
    ImuData current_data;
    std::mutex data_mutex;
    // 最近一次收到下位机数据的时刻（用于断连判定）
    std::chrono::steady_clock::time_point last_update_{std::chrono::steady_clock::now()};
};
