/**
 * @file    ModbusTcpServer.cpp
 * @brief   Modbus TCP 服务端实现
 *
 * 提供 0x03 读保持寄存器、0x06 写单寄存器、0x10 写多寄存器的 Modbus TCP
 * 服务；读写事件通过 EventBus（"from_modbus"/"to_modbus"）与控制器交互，
 * 寄存器区由 modbus_mapping 维护。
 */
#include "ModbusTcpServer.h"
#include <iostream>
#include <cstring>
#include <log.h>

/**
 * @brief 构造函数：订阅 "to_modbus" 事件
 */
ModbusServer::ModbusServer(EventBus& bus) : bus_(bus) {
    // 订阅控制命令事件
    bus_.subscribe<ModbusDataEvent>("to_modbus",
        [this](const ModbusDataEvent& event){ returnModbusData(event); });
}

/** @brief 析构：停止服务并释放 Modbus 资源 */
ModbusServer::~ModbusServer() {
    stop();
}

/**
 * @brief 启动 Modbus TCP 服务
 * @param port 监听端口
 * @return 成功返回 true；创建上下文/映射/监听失败返回 false
 * @note 单客户端模式（max 1 connection），内部阻塞运行 serverLoop
 */
bool ModbusServer::start(int port) {
    ctx_ = modbus_new_tcp("192.168.0.200", port);
    if (!ctx_) {
        AINFO << "Failed to create modbus context\n";
        return false;
    }

    mapping_ = modbus_mapping_new(0, 0, 0x2030, 0x2030);
    if (!mapping_) {
        AINFO << "Failed to allocate modbus mapping\n";
        modbus_free(ctx_);
        return false;
    }

    listen_fd_ = modbus_tcp_listen(ctx_, 1);
    if (listen_fd_ < 0) {
        AINFO << "Listen failed\n";
        return false;
    }

    running_ = true;
    serverThread_ = std::thread([this]{ serverLoop(); });
    serverThread_.join();
    return true;
}

/**
 * @brief 停止服务：复位运行标志，回收线程、映射与上下文
 */
void ModbusServer::stop() {
    running_ = false;
    if (serverThread_.joinable()) serverThread_.join();
    if (mapping_) modbus_mapping_free(mapping_);
    if (ctx_) modbus_free(ctx_);
}

/**
 * @brief 服务主循环：等待客户端接入，按功能码分发处理请求，
 *        客户端断开后回到 accept 状态重新等待
 */
void ModbusServer::serverLoop() {
    // int server_socket = modbus_tcp_listen(ctx_, 1);
    // modbus_tcp_accept(ctx_, &listen_fd_);

    while (running_) {
        AINFO << "Waiting for new client..." << std::endl;
        int client_socket = modbus_tcp_accept(ctx_, &listen_fd_);
        if (client_socket < 0) {
            perror("modbus_tcp_accept failed");
            continue;
        }
        AINFO << "Client connected." << std::endl;

        while (running_) {
            int rc = modbus_receive(ctx_, query);
            if (rc > 0) {
                uint8_t func_code = query[7];
                AINFO << "modbus " << std::hex << static_cast<int>(func_code);
                switch (func_code) {
                    // 0x03：读保持寄存器——发布 GET 事件，
                    // 由控制器填充映射寄存器区后统一回帧
                    case 0x03:
                        {
                            uint16_t addr = query[8] << 8 | query[9];
                            uint16_t count = query[10] << 8 | query[11];
                            ModbusDataEvent event{"GET", addr, count, count*2, (uint8_t*)&mapping_->tab_registers[addr]};
                            bus_.publish("from_modbus", event);
                            uint16_t num = event.frame[1] << 8 | event.frame[0];
                            AINFO << "reply " << static_cast<int>(num);

                            AINFO << "nb_registers=" << mapping_->nb_registers;
                            if (addr + count > mapping_->nb_registers) {
                                AINFO << "请求超出范围，modbus_reply 会返回异常";
                            }
                            // changeWordOrder((uint8_t*)&mapping_->tab_registers[addr], count*2);
                            modbus_reply(ctx_, query, rc, mapping_);
                            break;
                        }

                    // 0x06：写单寄存器——回帧后发布 POST 事件（count=1）
                    case 0x06:
                        {
                            uint16_t addr = query[8] << 8 | query[9];
                            uint16_t count = 1;
                            ModbusDataEvent event{"POST", addr, count, count*2, (uint8_t*)&mapping_->tab_registers[addr]};
                            modbus_reply(ctx_, query, rc, mapping_);
                            bus_.publish("from_modbus", event);
                            break;
                        }

                    // 0x10：写多寄存器——回帧后发布 POST 事件
                    case 0x10:
                        {
                            uint16_t addr = query[8] << 8 | query[9];
                            uint16_t count = query[10] << 8 | query[11];
                            ModbusDataEvent event{"POST", addr, count, count*2, (uint8_t*)&mapping_->tab_registers[addr]};
                            modbus_reply(ctx_, query, rc, mapping_);
                            bus_.publish("from_modbus", event);
                            break;
                        }

                    default:
                        break;
                }
            } else if (rc == -1) {
                perror("modbus_receive error");
                AINFO << "Client disconnected.\n";
                break; // 跳出内层循环，重新accept新客户端
            }
        }
    }

    close(listen_fd_);
}

/**
 * @brief "to_modbus" 事件回调：当前版本仅保留接口（打印日志）
 */
void ModbusServer::returnModbusData(const ModbusDataEvent &event) {
    AINFO << "return bus";
}

/**
 * @brief 将数据区按相邻两字节交换（大小端调整辅助函数）
 */
void ModbusServer::changeByteOrder(uint8_t* data, size_t len) {
    // 对每两个字节进行交换
    for (size_t i = 0; i + 1 < len; i += 2)
    {
        uint8_t tmp = data[i];
        data[i] = data[i + 1];
        data[i + 1] = tmp;
    }
}

/**
 * @brief 将寄存器组中的字顺序整体对调（用于多字数据的字序调整）
 */
void ModbusServer::changeWordOrder(uint8_t* data, size_t len) {
    if (len <= 2)
        return;

    size_t wordCount = len / 2;

    for (size_t i = 0; i < wordCount / 2; ++i) {
        size_t left  = i * 2;
        size_t right = (wordCount - 1 - i) * 2;

        // 交换两个 word（每个 word 2 字节）
        uint8_t tmp0 = data[left];
        uint8_t tmp1 = data[left + 1];

        data[left]     = data[right];
        data[left + 1] = data[right + 1];

        data[right]     = tmp0;
        data[right + 1] = tmp1;
    }
}
