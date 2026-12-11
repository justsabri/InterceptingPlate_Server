/**
 * @file    ModbusRTUServer.cpp
 * @brief   Modbus RTU 服务的全局事件总线定义
 */

#include "ModbusRTUServer.h"
#include "modbus_rtu_bus.h"
using namespace std;


// RTU 通信全局事件总线：发布 "from_modbus_rtu"/"to_imu"/"to_modbus_rtu" 等事件
EventBus modbus_bus_;

