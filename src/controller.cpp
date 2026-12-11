/**
 * @file    controller.cpp
 * @brief   截流板控制软件核心控制器实现
 *
 * 负责：加载运行配置；接收 WebSocket / TCP / Modbus RTU 三路控制指令；
 * 手动模式下按航速安全阈值限幅后直接下发位置指令，自动模式下将
 * 惯导/电机数据送入算法线程（PID），算法结果校验后转换为电机角度下发；
 * 聚合监控系统状态回调并完成安全处理（停机/回零）；
 * 对外输出 Modbus 寄存器、JSON、TCP 数据，并记录 CSV 运行数据。
 */
#include "controller.h"
#include <iostream>
#include <log.h>
#include <filesystem>
#include <fstream>
#include "data_center.h"
#include <chrono>
#include <iomanip>
#include <algorithm>

#ifdef MODBUSRTU_COMMUNICATION
#include "modbus_rtu_bus.h"
extern EventBus modbus_bus_;
#endif

Controller::Controller(EventBus& bus) : event_bus_(bus), thread_pool_(1),
                                        auto_mode_(0) {
    AERROR << &event_bus_;
#ifdef WEBSOCKET_COMMUNICATION
    event_bus_.subscribe<nlohmann::json>("from_ws", [this](const json j) {
        handle_message(j);  // 当 WebSocket 服务端发来数据时，进行处理
    });
#elif MODBUSTCP_COMMUNICATION
    event_bus_.subscribe<ModbusDataEvent>("from_modbus", [this](const ModbusDataEvent event) {
        handle_message(event);
    });
#elif MODBUSRTU_COMMUNICATION
    modbus_bus_.subscribe<ModbusData>("from_modbus_rtu", [this](const ModbusData& data) {
        AINFO<<"Controller收到Modbus RTU数据更新事件";
        handle_message(data);
    });
#elif TCP_COMMUNICATION
    event_bus_.subscribe<Server_Ctrl>("from_tcp", [this](const Server_Ctrl ctl) {
        handle_message(ctl);
    });
#endif
    alg_processor_ = std::make_unique<AlgProcessor>();
    motor_ctrl_ = std::make_unique<MotorController>();

    ctl_params_.auto_mode = 0xFF;
    ctl_params_.auto_mode = 0xFF;

    // 初始化CSV文件
    initCSVFile();
}

/**
 * @brief 控制器启动：加载 config/config.json，初始化数据中心、算法线程、
 *        电机控制与监控系统，并注册状态回调
 * @note 配置文件缺失或打开失败时直接返回，不做后续初始化
 */
void Controller::start() {
    // 读取配置
    namespace fs = std::filesystem;

    fs::path config_path = fs::current_path() / "config/config.json";
    AINFO << "JSON" << config_path << "cur " << fs::current_path();

    if (!fs::exists(config_path)) {
        AINFO << "Config file does not exist: " << config_path;
        return;
    }
    // config_path = "/home/zlg/server/0730/InterceptingPlate_new/config/config.json";
    std::ifstream config_file(config_path);
    if (!config_file) {
        AINFO << "JSON fail" << config_path << "cur " << fs::current_path();
        return;
    }
    nlohmann::json config = nlohmann::json::parse(config_file);
    // 解析电机配置：按 location 字段划分左/右电机列表并统计电机数量
    memset(&config_info_, 0, sizeof(Config_Info));
    for (const auto& [motor_id, motor_info] : config["motors"].items()) {
        config_info_.motor_num++;
        config_info_.motor_id.push_back(std::stoi(motor_id, nullptr, 16));
        if (motor_info["location"] == "left") {

		config_info_.left_motor.push_back(std::stoi(motor_id,nullptr,16));

        } else if (motor_info["location"] == "right") {

		config_info_.right_motor.push_back(std::stoi(motor_id,nullptr,16));

        }
    }
    AINFO << "num " << config_info_.motor_num << "num addr " << std::hex << &config_info_.motor_num;
    config_info_.max_ext = config["max_ext"].get<float>();
    config_info_.ext2deg.a = config["ext2deg"]["a"].get<float>();
    config_info_.ext2deg.b = config["ext2deg"]["b"].get<float>();
    config_info_.ext2deg.x_min = config["ext2deg"]["x_min"].get<float>();
    config_info_.ext2deg.x_max = config["ext2deg"]["x_max"].get<float>();
  
    // 读取数据采集频率与监控回调频率配置（单位 Hz）
    int motor_freq = config["motor_freq"].get<int>();

    int imu_freq = config["imu_freq"].get<int>();

    int pc_freq = config["pc_freq"].get<int>();

    int cb_freq = config["cb_freq"].get<int>();
 
    AINFO << "==========Left motor IDs:";
    for (auto id : config_info_.left_motor) {
    AINFO << id;
    }
    AINFO << "==========Right motor IDs:";
    for (auto id : config_info_.right_motor) {
    AINFO << id;
    }

    // 初始化算法
    std::function<void(AlgResult&)> alg_cb = [this](AlgResult res) {
        thread_pool_.enqueue([this](const AlgResult res) {
            AERROR<<"调用自动算法"<<res.new_left<<res.new_right;
            excuteAlgCmd(res);
        }, res);
    };

    alg_processor_->set_callback(alg_cb);
   

   
    // 初始化数据中心回调函数
    DataCenter::instance().initDataContainer(motor_freq, imu_freq, pc_freq);
    motor_data_cb = [this](std::map<int, MotorData> data) {
        alg_package_.motor_data = data;
        AWARN<<"传入电机数据=====================";
        tryProcess();
    };
    
    imu_data_cb = [this](ImuData data) {
        alg_package_.imu_data = data;
         AWARN<<"传入惯导数据=====================";
        tryProcess();
    };
  
     // 初始化电机执行
    motor_ctrl_ = std::make_unique<MotorController>();
    // motor_ctrl_->init_motor_reverse_position();

    // 初始化状态监测
    std::function<void(DataPack)> state_cb = [this](DataPack data) {
        {
            std::lock_guard<std::mutex> l(data_mutex_);
            monitor_pack_ = data;
        }
        sendDataToClient(STATE_DATA, (void*)&monitor_pack_);
        tryHandleError();
        // 写入CSV数据
        writeCSVData();
    };

    monitor_system_ = std::make_unique<MonitoringSystem>();
    monitor_system_->init(cb_freq, state_cb);
 
    monitor_system_->StartAll();
   
     // 启动一个处理线程
    alg_worker_= std::thread(&AlgProcessor::process_data, alg_processor_.get());
}

/**
 * @brief 按编译期通信方式（WebSocket/TCP）异步向客户端推送数据
 * @param type 数据类型（当前仅 STATE_DATA）
 * @param data 数据指针（DataPack 等结构体）
 */
void Controller::sendDataToClient(Data_Type type, void* data) {
#ifdef WEBSOCKET_COMMUNICATION
    thread_pool_.enqueue([this](Data_Type type, void* data){
        json j;
        convertStructToJson(type, data, j);
        AINFO << "send data to client";
        AINFO << j.dump(4);
        event_bus_.publish("to_ws", j);  // 发布事件，WebSocket 服务端会收到并主动发送到客户端
        AERROR << "END";
    }, type, data);
#elif MODBUSTCP_COMMUNICATION
    // 不需要主动发送
#elif TCP_COMMUNICATION
    thread_pool_.enqueue([this](void* data){
        Server_Info info;
        convertStructToTcp(data, info);
        AINFO << "send data to tcp client";
        event_bus_.publish("to_tcp", info);  // 发布事件，tcp 服务端会收到并主动发送到客户端
        AERROR << "END";
    }, data);
#endif
}

/**
 * @brief 处理 WebSocket/JSON 控制指令：STOP 停止、MANUAL 手动伸出、AUTO 自动模式
 * @param j 指令 JSON（command.control_mode + 各模式参数）
 */
void Controller::handle_message(const json& j) {
    auto func = [this](const json& j) {
        try {
            // 从JSON对象中获取command对象
            const json& command = j["command"];
            // 获取控制模式（MANUAL或AUTO）
            std::string controlMode = command["control_mode"].get<std::string>();

            // 根据控制模式进行分支处理
            if (controlMode == "STOP") {
                auto_mode_ = 0;
                // 清除自动模式的资源
                DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, this);
                DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, this);
            } else if (controlMode == "MANUAL") {
                // 清除自动模式的资源
                DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, this);
                DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, this);
                alg_processor_->clear();
                auto_mode_ = 0;

                // 获取手动控制参数
                const json& manual_params = command["manual_params"];
                // 获取截流板伸长度参数
                const json& extension = manual_params["extension"];

                // 解析两个截流板的设定值
                float plate_1 = extension["plate_1"].get<float>();
                float plate_2 = extension["plate_2"].get<float>();

                // 在日志中记录手动控制请求
 
                AWARN << "==========MANUAL mode " << ": plate_1=" << plate_1 << ", plate_2=" << plate_2;
                double theta_1 = yToTheta(plate_1*config_info_.max_ext);
                double theta_2 = yToTheta(plate_2*config_info_.max_ext);
                AWARN <<"=========角度："<<theta_1<<"========"<<theta_2;
                // 控制 moter_ctrl执行对应命令
                ctrl_motor(theta_1, theta_2);
                json j_MANNUAL;
                j_MANNUAL["response"] = "MANUAL";
                event_bus_.publish("to_ws", j_MANNUAL);
            } else if (controlMode == "AUTO") {
                // 获取自动模式参数（这里假设是一个整数模式）
                int mode = command["auto_params"].get<int>();
                AINFO << "AUTO mode " << auto_mode_ << ": mode=" << mode;
                json j_AUTO;
                j_AUTO["response"] = "AUTO";
                j_AUTO["mode"] = mode;
                event_bus_.publish("to_ws", j_AUTO);
                if (auto_mode_ == 0 && mode != 0) {
                    auto_mode_ = mode;
                    AERROR<<"进入自动模式=================================";
                    // 向数据中心注册算法topic数据和data_cb，等待数据中心回数据,数据中心回数据后立即push给算法，等待算法结果
                    DataCenter::instance().subscribe<ImuData>(Topic::ImuStatus, imu_data_cb, this);
                    DataCenter::instance().subscribe<std::map<int, MotorData>>(Topic::MotorStatus, motor_data_cb, this);
                    AERROR<<"注册回调成功=================================";
                } else if (mode == 0 && auto_mode_ != 0) {
                    // 清除自动模式的资源
                    DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, this);
                    DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, this);
                    alg_processor_->clear();
                    auto_mode_ = 0;
                } else if (mode != auto_mode_) {
                    auto_mode_ = mode;
                    // 清除自动模式的资源
                    DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, this);
                    DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, this);
                    // 控制 moter_ctrl执行对应命令
                    ctrl_motor(0, 0);
                    std::this_thread::sleep_for(std::chrono::milliseconds(1300));
                    // 向数据中心注册算法topic数据和data_cb，等待数据中心回数据,数据中心回数据后立即push给算法，等待算法结果
                    DataCenter::instance().subscribe<ImuData>(Topic::ImuStatus, imu_data_cb, this);
                    DataCenter::instance().subscribe<std::map<int, MotorData>>(Topic::MotorStatus, motor_data_cb, this);
                }
            
            }
            else if(controlMode == "PoweOff"){
                system("sudo shut down -h now");
            }
            else {
                // 记录无效的控制模式
                AWARN << "Invalid control mode " << controlMode;
                throw std::runtime_error("Invalid control mode: " + controlMode);
            }
        } catch (const std::exception & e) {
            // 记录命令处理中的异常
            AERROR << "Command processing error: " << e.what();
        }
    };

    thread_pool_.enqueue(func, j);
}

/**
 * @brief 处理 TCP 控制指令：ctrl_mode=1 自动、ctrl_mode=2 手动
 *        （手动伸出量按当前航速安全阈值限幅）；shutdown 非 0 时执行关机
 * @param ctl TCP 控制结构（模式 + 左右伸出量 + 关机标志）
 */
void Controller::handle_message(const Server_Ctrl& ctl) {
    if (ctl.shutdown) {
        system("sudo shut down -h now");
    }

    // 手动模式
    if (ctl.ctrl_mode == 2) {
        // 清除自动模式的资源
        DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, this);
        DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, this);
        alg_processor_->clear();
        auto_mode_ = 0;

        AINFO << "==========MANUAL mode " << ": plate_1=" << ctl.ext_left << ", plate_2=" << ctl.ext_right;
        // 手动指令按当前航速对应的安全阈值限幅
        float manual_limit = safe_ext_.getMaxExtensionRatio(monitor_pack_.imu_state.speed);
        float manual_left = std::max(0.0f, std::min(ctl.ext_left, manual_limit));
        float manual_right = std::max(0.0f, std::min(ctl.ext_right, manual_limit));
        AINFO << "手动安全阈值: 航速=" << monitor_pack_.imu_state.speed << "kn, 比率=" << manual_limit
              << ", 左=" << ctl.ext_left << "->" << manual_left << ", 右=" << ctl.ext_right << "->" << manual_right;
        double theta_1 = yToTheta(manual_left*config_info_.max_ext);
        double theta_2 = yToTheta(manual_right*config_info_.max_ext);
        AINFO <<"=========角度："<<theta_1<<"========"<<theta_2;
        // 控制 moter_ctrl执行对应命令
        ctrl_motor(theta_1, theta_2);
    } else if (ctl.ctrl_mode == 1) {
        AINFO << "进入自动模式=================================";
        auto_mode_ = 1;
        // 向数据中心注册算法topic数据和data_cb，等待数据中心回数据,数据中心回数据后立即push给算法，等待算法结果
        DataCenter::instance().subscribe<ImuData>(Topic::ImuStatus, imu_data_cb, this);
        DataCenter::instance().subscribe<std::map<int, MotorData>>(Topic::MotorStatus, motor_data_cb, this);
        AINFO << "注册回调成功=================================";
    } else if (ctl.ctrl_mode == 0) {
        AINFO << "进入待机模式=================================";
        // 清除自动模式的资源
        auto_mode_ = 0;
        DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, this);
        DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, this);
    }
}

static void auto_ctrl(void* ptr) {
    if (!ptr)
        return;
    Controller* ctl = (Controller*)ptr;
    AINFO << "modbus auto ctrl " << ctl->ctl_params_.mode << " " << ctl->ctl_params_.auto_mode << " " << ctl->last_ctl_params_.mode;
    ctl->last_ctl_params_.mode = ctl->ctl_params_.mode;
    if (ctl->ctl_params_.mode == 0 && ctl->last_ctl_params_.mode != 0) {
        // 清除自动模式的资源
        DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, ctl);
        DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, ctl);
        // 控制 moter_ctrl执行对应命令
        ctl->ctrl_motor(0, 0);
    } else if (ctl->ctl_params_.mode == 1) {
        if (ctl->ctl_params_.auto_mode == 0xFF) {
            return;
        }
        ctl->auto_mode_ = ctl->ctl_params_.auto_mode;
        if (ctl->last_ctl_params_.mode == 1) {
            return;
        }
        DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, ctl);
        DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, ctl);
        // 控制 moter_ctrl执行对应命令
        ctl->ctrl_motor(0, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(1300));
        
        // 向数据中心注册算法topic数据和data_cb，等待数据中心回数据,数据中心回数据后立即push给算法，等待算法结果
        DataCenter::instance().subscribe<ImuData>(Topic::ImuStatus, ctl->imu_data_cb, ctl);
        DataCenter::instance().subscribe<std::map<int, MotorData>>(Topic::MotorStatus, ctl->motor_data_cb, ctl);
    }
}

/**
 * @brief 处理 Modbus TCP 读写事件：按寄存器地址查表，将读写内容与内部
 *        参数/状态（ctl_params_、monitor_pack_）相互映射
 * @param event 寄存器事件（GET/POST + 地址 + 数量 + 数据帧）
 */
void Controller::handle_message(const ModbusDataEvent &event) {
    // 寄存器映射表：寄存器地址 → 内部字段指针 + 可选写回调
    // GET 时把字段值拷入应答帧；POST 时回写字段并触发回调（手动限幅/模式切换等）
    static ModbusParamItem modbus_param_table[] = {
        {"mode", &ctl_params_.mode, 0x1001, auto_ctrl},
        {"ctl_ext_left", &ctl_params_.ext_left, 0x1002, [](void* ptr){
            Controller* ctl = (Controller*)ptr;
            if (std::fabs(ctl->ctl_params_.ext_left - ctl->last_ctl_params_.ext_left) < 0.001) {
                return;
            }
            AINFO << "modbus ext " << std::fabs(ctl->ctl_params_.ext_left - ctl->last_ctl_params_.ext_left);
            ctl->last_ctl_params_.ext_left = ctl->ctl_params_.ext_left;
            // 手动指令按当前航速对应的安全阈值限幅
            float ratio = ctl->safe_ext_.getMaxExtensionRatio(ctl->monitor_pack_.imu_state.speed);
            float limited = std::max(0.0f, std::min(ctl->ctl_params_.ext_left, ratio));
            double degree = ctl->yToTheta(limited * ctl->config_info_.max_ext);
            AINFO << "手动安全阈值(左): 航速=" << ctl->monitor_pack_.imu_state.speed << "kn, 比率=" << ratio
                  << ", 指令=" << ctl->ctl_params_.ext_left << "->" << limited;
            AINFO << "modbus " << degree << " " << limited;
            ctl->ctrl_motor(degree, std::nullopt);
        }},
        {"ctl_ext_right", &ctl_params_.ext_right, 0x1004, [](void* ptr){
            Controller* ctl = (Controller*)ptr;
            if (std::fabs(ctl->ctl_params_.ext_right - ctl->last_ctl_params_.ext_right) < 0.001) {
                return;
            }
            ctl->last_ctl_params_.ext_right = ctl->ctl_params_.ext_right;
            // 手动指令按当前航速对应的安全阈值限幅
            float ratio = ctl->safe_ext_.getMaxExtensionRatio(ctl->monitor_pack_.imu_state.speed);
            float limited = std::max(0.0f, std::min(ctl->ctl_params_.ext_right, ratio));
            double degree = ctl->yToTheta(limited * ctl->config_info_.max_ext);
            AINFO << "手动安全阈值(右): 航速=" << ctl->monitor_pack_.imu_state.speed << "kn, 比率=" << ratio
                  << ", 指令=" << ctl->ctl_params_.ext_right << "->" << limited;
            AINFO << "modbus " << degree << " " << limited;
            ctl->ctrl_motor(std::nullopt, degree);
        }},
        {"auto_mode", (void*)(uint8_t*)&ctl_params_.auto_mode, 0x1006, auto_ctrl},
        {"rudder", (void*)(uint8_t*)&ctl_params_.rudder, 0x1007, [](void* ptr){
            Controller* ctl = (Controller*)ptr;
            AINFO << "modbus rudder" << ctl->ctl_params_.rudder;
            if (ctl->alg_package_.imu_data.has_value()) {
                ctl->alg_package_.imu_data.value().rudder = ctl->ctl_params_.rudder;
                AINFO << "modbus " << ctl->ctl_params_.rudder;
            }
        }},
        {"speed", (void*)((uint8_t*)&monitor_pack_ + offsetof(DataPack, imu_state) + offsetof(ImuStateData, speed)), 0x2001, nullptr},
        {"ext_left_limit", (void*)(uint8_t*)&monitor_pack_.motor_state[config_info_.left_motor[0]].plate, 0x2003, nullptr},
        {"ext_right_limit", (void*)(uint8_t*)&monitor_pack_.motor_state[config_info_.right_motor[0]].plate, 0x2005, nullptr},
        {"ext_left", (void*)(uint8_t*)&monitor_pack_.motor_state[config_info_.left_motor[0]].plate, 0x2007, nullptr},
        {"ext_right", (void*)(uint8_t*)&monitor_pack_.motor_state[config_info_.right_motor[0]].plate, 0x2009, nullptr},
        {"motor_num", (void*)(uint8_t*)&config_info_.motor_num, 0x2011, nullptr},
        {"motor1_state", (void*)(uint8_t*)&monitor_pack_.motor_state[1].alarm_code, 0x2012, nullptr},
        {"motor2_state", (void*)(uint8_t*)&monitor_pack_.motor_state[2].alarm_code, 0x2013, nullptr},
        {"motor3_state", (void*)(uint8_t*)&monitor_pack_.motor_state[3].alarm_code, 0x2014, nullptr},
        {"motor4_state", (void*)(uint8_t*)&monitor_pack_.motor_state[4].alarm_code, 0x2015, nullptr},
        {"imu_state", (void*)(uint8_t*)&monitor_pack_.imu_state.alarm_code, 0x2016, nullptr},
        {"pc_state", (void*)(uint8_t*)&monitor_pack_.pc_state.alarm_code, 0x2017, nullptr},
        // {"yaw", (void*)(uint8_t*)&monitor_pack_.imu_state.yaw, 0x2018, nullptr},
        {"pitch", (void*)(uint8_t*)&monitor_pack_.imu_state.pitch, 0x2020, nullptr},
        {"roll", (void*)(uint8_t*)&monitor_pack_.imu_state.roll, 0x2022, nullptr},
    };


    AINFO << event.func << " " << std::hex << event.addr << " " << event.count;
    for (int i = 0; i < sizeof(modbus_param_table)/sizeof(ModbusParamItem); i++) {
        ModbusParamItem& item = modbus_param_table[i];
        // AINFO << "addr: " << item.modbus_addr << " " << event.addr;
        if (item.modbus_addr == event.addr) {
            if (event.func == "POST") {
                memcpy(item.pointer, event.frame, event.len);

                if (event.len == 4) {
                    int32_t value =
                        static_cast<int32_t>(event.frame[3]) |
                        (static_cast<int32_t>(event.frame[2]) << 8) |
                        (static_cast<int32_t>(event.frame[1]) << 16) |
                        (static_cast<int32_t>(event.frame[0]) << 24);
                    AINFO << "creply4 " << static_cast<float>(value);
                    AINFO << "creply4 " << std::hex << static_cast<int32_t>(event.frame[0]) << " "
                          << std::hex << static_cast<int32_t>(event.frame[1]) << " "
                          << std::hex << static_cast<int32_t>(event.frame[2]) << " "
                          << std::hex << static_cast<int32_t>(event.frame[3]);
                }

                if (item.handler_ptr) {
                    thread_pool_.enqueue([this, item](Controller* ctl){item.handler_ptr(ctl); }, this);
                }
            } else if (event.func == "GET") {
                AINFO << item.name << " " <<std::hex<< item.pointer;
                if (item.name == "ext_left") {
                    float v = thetaToY(monitor_pack_.motor_state[config_info_.left_motor[0]].plate) / config_info_.max_ext;
                    AINFO << "V " << v;
                    memcpy(event.frame, &v, event.len);
                } else if (item.name == "ext_right") {
                    float v = thetaToY(monitor_pack_.motor_state[config_info_.right_motor[0]].plate) / config_info_.max_ext;
                    memcpy(event.frame, &v, event.len);
                    AINFO << "V " << v;
                } else if (item.name == "ext_left_limit" || item.name == "ext_right_limit") {
                    float v = safe_ext_.getMaxExtensionRatio(monitor_pack_.imu_state.speed);
                    memcpy(event.frame, &v, event.len);
                    AINFO << "V " << v;
                } else {
                    memcpy(event.frame, item.pointer, event.len);
                }

                uint16_t num = event.frame[1] << 8 | event.frame[0];
                AINFO << "creply " << static_cast<int>(num);
                if (event.len == 4) {
                    int32_t value =
                        static_cast<int32_t>(event.frame[3]) |
                        (static_cast<int32_t>(event.frame[2]) << 8) |
                        (static_cast<int32_t>(event.frame[1]) << 16) |
                        (static_cast<int32_t>(event.frame[0]) << 24);
                    AINFO << "creply4 " << static_cast<float>(value) << " " << *(float*)item.pointer;
                    AINFO << std::hex << static_cast<int32_t>(event.frame[0]) << " "
                          << std::hex << static_cast<int32_t>(event.frame[1]) << " "
                          << std::hex << static_cast<int32_t>(event.frame[2]) << " "
                          << std::hex << static_cast<int32_t>(event.frame[3]);
                }
            }
            break;
        }
    }
}

/**
 * @brief 处理 Modbus RTU 数据：
 *        dataFlow=0x03 时填充 2001 状态区（航速/阈值/伸出量/电机与惯导、
 *        下位机状态码/姿态）并发布到 RTU 总线；
 *        dataFlow=0x10 时解析写寄存器得到控制指令（模式/伸出量/船舶数据），
 *        与 JSON/TCP 路径一致：手动按安全阈值限幅、自动切换并订阅数据
 * @note 自动模式对"模式/自动参数/伸出量均未变化"的重复写指令直接跳过
 */
void Controller::handle_message(const ModbusData &data) {
#ifdef MODBUSRTU_COMMUNICATION
    if (data.dataFlow == 0x03) {  // 填充数据到data中
        ModbusData tmp;
        // 填充状态数据
        tmp.currentSpeed = monitor_pack_.imu_state.speed;
        tmp.leftExtendThreshold = safe_ext_.getMaxExtensionRatio(monitor_pack_.imu_state.speed);
        tmp.rightExtendThreshold = safe_ext_.getMaxExtensionRatio(monitor_pack_.imu_state.speed);
        
        if (monitor_pack_.motor_state.count(config_info_.left_motor[0]) > 0) {
            tmp.leftCurrentExtend = thetaToY(monitor_pack_.motor_state[config_info_.left_motor[0]].plate) / config_info_.max_ext;
	    tmp.leftCurrentExtend = std::max(0.0f, tmp.leftCurrentExtend);
	    tmp.leftCurrentExtend = std::min(1.0f, tmp.leftCurrentExtend);
	    tmp.leftCurrentExtend = std::round(tmp.leftCurrentExtend * 100.0f) / 100.0f;
        }
        if (monitor_pack_.motor_state.count(config_info_.right_motor[0]) > 0) {
            tmp.rightCurrentExtend = thetaToY(monitor_pack_.motor_state[config_info_.right_motor[0]].plate) / config_info_.max_ext;
	    tmp.rightCurrentExtend = std::max(0.0f, tmp.rightCurrentExtend);
	    tmp.rightCurrentExtend = std::min(1.0f, tmp.rightCurrentExtend);
	    tmp.rightCurrentExtend = std::round(tmp.rightCurrentExtend * 100.0f) / 100.0f;
        }
        
        tmp.motorCount = config_info_.motor_num;
        for (int i = 0; i < config_info_.motor_num; i++) {
            int motor_id = config_info_.motor_id[i];
            if (monitor_pack_.motor_state.count(motor_id) > 0) {
                switch (i) {
                    case 0:
                        tmp.motor1Status = monitor_pack_.motor_state[motor_id].alarm_code;
                        break;
                    case 1:
                        tmp.motor2Status = monitor_pack_.motor_state[motor_id].alarm_code;
                        break;
                    case 2:
                        tmp.motor3Status = monitor_pack_.motor_state[motor_id].alarm_code;
                        break;
                    case 3:
                        tmp.motor4Status = monitor_pack_.motor_state[motor_id].alarm_code;
                        break;
                }
            }
        }
        
        tmp.imuStatus = monitor_pack_.imu_state.alarm_code; // 惯导状态码（监控层实时值，含断连 209）
        tmp.slaveStatus = monitor_pack_.pc_state.alarm_code;
        tmp.currentPitch = monitor_pack_.imu_state.pitch;
        tmp.currentRoll = monitor_pack_.imu_state.roll;
        AINFO<<"更新数据到rtu中";
        modbus_bus_.publish("to_modbus_rtu", tmp);
    } else if (data.dataFlow == 0x10) { // 从data中获取指令
        // 检查是否与上一次指令相同，相同则跳过处理
        if (data.controlMode == last_modbus_data_.controlMode &&
            data.autoModeParam == last_modbus_data_.autoModeParam &&
            std::fabs(data.manualLeftExtend - last_modbus_data_.manualLeftExtend) < 0.001 &&
            std::fabs(data.manualRightExtend - last_modbus_data_.manualRightExtend) < 0.001) {
            AINFO << "收到相同的指令，跳过处理";
            return; // 指令相同，跳过处理
        }
        
        // 处理写入请求
        if (data.controlMode == 2) { // 自动模式
            AINFO << "自动模式 " << data.autoModeParam;
            auto_mode_ = data.autoModeParam;
            if (auto_mode_ != 0) {
                // 向数据中心注册算法topic数据和data_cb
                DataCenter::instance().subscribe<ImuData>(Topic::ImuStatus, imu_data_cb, this);
                DataCenter::instance().subscribe<std::map<int, MotorData>>(Topic::MotorStatus, motor_data_cb, this);
            }
        } else if (data.controlMode == 1) { // 手动模式
            AINFO << "手动模式 " << data.manualLeftExtend << " " << data.manualRightExtend;
            // 清除自动模式的资源
            DataCenter::instance().unsubscribe<ImuData>(Topic::ImuStatus, this);
            DataCenter::instance().unsubscribe<std::map<int, MotorData>>(Topic::MotorStatus, this);
            alg_processor_->clear();
            auto_mode_ = 0;
            
            // 处理手动控制参数（按当前航速对应的安全阈值限幅）
            float manual_limit = safe_ext_.getMaxExtensionRatio(data.speed);
            float manual_left = std::max(0.0f, std::min(data.manualLeftExtend, manual_limit));
            float manual_right = std::max(0.0f, std::min(data.manualRightExtend, manual_limit));
            AINFO << "手动安全阈值: 航速=" << data.speed << "kn, 比率=" << manual_limit
                  << ", 左=" << data.manualLeftExtend << "->" << manual_left
                  << ", 右=" << data.manualRightExtend << "->" << manual_right;
            double theta1 = yToTheta(manual_left * config_info_.max_ext);
            double theta2 = yToTheta(manual_right * config_info_.max_ext);
            ctrl_motor(theta1, theta2);
        }
        
        // 保存当前指令作为上一次指令
        last_modbus_data_ = data;
    }
#endif
}

// ==================== 数据转换与上报 ====================

/**
 * @brief 将状态数据包转换为 WebSocket 上报 JSON
 *        （navigation 导航、interceptor_status 截流板、devices 设备状态码、attitude 姿态）
 * @param type 数据类型
 * @param data 数据指针（DataPack）
 * @param j    输出 JSON
 */
void Controller::convertStructToJson(Data_Type type, void* data, json &j) {
    std::lock_guard<std::mutex> l(data_mutex_);
    if (data == nullptr)
        return;

    switch(type) {
        case STATE_DATA:
            {
                AINFO << "MOTOR ";
                DataPack pack = *(DataPack*)(data);
                AINFO << "MOTOR " << config_info_.motor_num << " " << pack.motor_state.size();
                j["data"]["navigation"] = {
                    {"enable", true},
                    {"yaw",pack.imu_state.yaw},
                    {"speed", pack.imu_state.speed}
                };
                alg_package_.in.max_extension = safe_ext_.getMaxExtensionRatio(pack.imu_state.speed) * config_info_.max_ext;
                alg_package_.in.current_speed = pack.imu_state.speed;
                alg_package_.in.pitch_current = pack.imu_state.pitch;
                alg_package_.in.heel_current = pack.imu_state.roll;
                alg_package_.in.left_current =  thetaToY(pack.motor_state[config_info_.left_motor[0]].plate);
                alg_package_.in.right_current = thetaToY(pack.motor_state[config_info_.right_motor[0]].plate) ;
                // ------------------------------------------------------------------------
                //测试用截流板安全阈值
                float test_plate_extension = 0.0;
                AWARN<<"=============测试速度："<<pack.imu_state.speed;
                // if(pack.imu_state.speed< 20){
                //     test_plate_extension = 1.0;
                // }
                // else if(pack.imu_state.speed >= 20.0 && pack.imu_state.speed < 40.0){
                //     test_plate_extension = -0.06*pack.imu_state.speed + 2.2;
                // }
                // ------------------------------------------------------------------------
                if(pack.imu_state.speed < 20){
                    test_plate_extension = 1.0;
                }
                else if(pack.imu_state.speed >= 20.0 && pack.imu_state.speed < 40.0){
                    //  这可能为负的了 20250814 
                    test_plate_extension = -0.06*pack.imu_state.speed + 2.2;
                    //-----------会存在小于0------------------
                    if(test_plate_extension < 0.0)
                    {
                        test_plate_extension = 0.0;
                    }
                }
                else{
                    test_plate_extension = 0.0;
                }
                // test_plate_extension = 1.0;
                AWARN<<"===============截流板伸出量阈值百分比："<<test_plate_extension*100.0;
                // ------------------------------------------------------------------------
                j["data"]["interceptor_status"] = {
                    {"enable", true},
                    {"extension", {
                        // {"plate_1", 0.0},
                        // {"plate_2", 0.0}
                        {"plate_1", safe_ext_.getMaxExtensionRatio(pack.imu_state.speed)},
                        {"plate_2", safe_ext_.getMaxExtensionRatio(pack.imu_state.speed)}
                    }},
                    {"current_ratio", {
                        {"plate_1", thetaToY(pack.motor_state[config_info_.left_motor[0]].plate) / config_info_.max_ext},
                        {"plate_2", thetaToY(pack.motor_state[config_info_.right_motor[0]].plate) / config_info_.max_ext}
                    }}
                };
                AWARN<<"=============左侧返回角度："<<pack.motor_state[config_info_.left_motor[0]].plate<<"  返回百分比： "
                    <<100.0*thetaToY(pack.motor_state[config_info_.left_motor[0]].plate) / config_info_.max_ext;


                std::vector<int> m_a_c;
                for (int i = 0; i < config_info_.motor_num; i++)
                {
                    m_a_c.push_back(pack.motor_state[config_info_.motor_id[i]].alarm_code);
                }
                
                j["data"]["devices"] = {
                    {"enable", true},
                    {"motor_num", config_info_.motor_num},
                    {"motor_alarm_code",m_a_c},
                    {"imu_alarm_code", pack.imu_state.alarm_code},
                    {"controller_alarm_code",pack.pc_state.alarm_code}
                };

                j["data"]["attitude"] = {
                    {"enable", true},
                    {"pitch_deg", -pack.imu_state.pitch},
                    {"roll_deg", pack.imu_state.roll}
                };

                j["data"]["timestamp"] = pack.imu_state.gps_time;
                
                break;
            }
        default:
            break;
    }
}

/**
 * @brief 将 "YYYYMMDDHHMMSS.mmm" 格式的 GPS 时间字符串转换为毫秒时间戳
 * @param time_str 时间字符串
 * @return Unix 毫秒时间戳；解析失败返回 0
 */
uint64_t parse_to_timestamp(const std::string& time_str) {
    // 解析字符串中的各个字段
    int year, month, day, hour, minute, second;
    int milliseconds;
    std::sscanf(time_str.c_str(), "%4d%2d%2d%2d%2d%2d.%3d", &year, &month, &day, &hour, &minute, &second, &milliseconds);

    // 创建 std::tm 结构体并填充解析的时间字段
    std::tm tm_time = {};
    tm_time.tm_year = year - 1900;  // std::tm 年份从 1900 开始
    tm_time.tm_mon = month - 1;     // std::tm 月份从 0 开始
    tm_time.tm_mday = day;
    tm_time.tm_hour = hour;
    tm_time.tm_min = minute;
    tm_time.tm_sec = second;

    // 使用 mktime 将 std::tm 转换为 Unix 时间戳（秒）
    std::time_t time_in_seconds = std::mktime(&tm_time);

    if (time_in_seconds == -1) {
        std::cerr << "Error: Invalid time" << std::endl;
        return 0;
    }

    // 将秒级时间戳转换为毫秒级
    uint64_t timestamp_ms = static_cast<uint64_t>(time_in_seconds) * 1000 + milliseconds;
    return timestamp_ms;
}

/**
 * @brief 将状态数据包转换为 TCP 上报结构（Server_Info）
 * @param data 数据指针（DataPack）
 * @param info 输出结构（航速/阈值/伸出量/各电机状态码/下位机状态/姿态）
 */
void Controller::convertStructToTcp(void* data, Server_Info &info) {
    DataPack pack = *(DataPack*)(data);
    info.speed = pack.imu_state.speed;
    info.ext_left_limit = safe_ext_.getMaxExtensionRatio(pack.imu_state.speed);
    info.ext_right_limit = safe_ext_.getMaxExtensionRatio(pack.imu_state.speed);
    info.ext_left = thetaToY(pack.motor_state[config_info_.left_motor[0]].plate) / config_info_.max_ext;
    info.ext_right = thetaToY(pack.motor_state[config_info_.right_motor[0]].plate) / config_info_.max_ext;
    info.motor_num = config_info_.motor_num;
    for (int i = 0; i < info.motor_num; i++) {
        info.motor_state.push_back(pack.motor_state[config_info_.motor_id[i]].alarm_code);
    }
    info.pc_state = pack.pc_state.alarm_code;
    info.heading = pack.imu_state.yaw;
    info.pitch = pack.imu_state.pitch;
    info.roll = pack.imu_state.roll;
    info.timestamp = parse_to_timestamp(pack.imu_state.gps_time);
}
//-------------------------------------------------------------------------------
// 纵倾/摇最优  模拟角度  根据伸出量  来变化 20250822

// 最优值为-2°，对应伸缩量为30mm
/**
 * @brief 由截流板伸出量（mm）估算纵倾/横摇角度
 *        （纵倾/摇最优测试用分段线性模拟，最优值 -2° 对应 30mm）
 * @param x 伸出量（0~50mm）
 * @return 模拟角度（°）；输入超范围返回 0
 */
double simulation_angle(double x) {
    if (x < 0 || x > 50) {
        return 0; // Return NaN if x is out of range
    } else if (x <= 10) {
        return -10 + 0.7 * x;
    } else if (x <= 20) {
        return 2 - 0.5 * x;
    } else if (x <= 30) {
        return 0.6 * x - 20;
    } else {
        return 7 - 0.3 * x;
    }
}



// ==================== 自动算法流程 ====================

/**
 * @brief 自动模式数据组装：惯导数据与电机数据均就绪时，填充算法输入
 *        （航速/纵倾/横倾/左右当前伸出量/安全阈值）并提交算法线程
 * @note 非自动模式（auto_mode_=0）直接返回；算法结果由回调 excuteAlgCmd 下发
 */
void Controller::tryProcess()
{
    if (auto_mode_ == 0) {
        return;
    }
    
    std::lock_guard<std::mutex> l(package_lock_);
    if (alg_package_.motor_data.has_value() && alg_package_.imu_data.has_value()) {
        AWARN<<"向自动控制算法传入数据=========================";
        alg_package_.in.mode = auto_mode_;
        // alg_package_.in.current_heading = alg_package_.imu_data.value().heading;
        //---------------------1、船舶当前舵角-------------------------------------
        // 20250822 田鸿宇 新算法用到  船舶  舵角参数
        // 船舶当前舵角
        // alg_package_.in.current_rudder = alg_package_.imu_data.value().current_rudder;
        //---------------------1、船舶当前舵角-------------------------------------
        // float n_s = alg_package_.imu_data.value().north_velocity;
        // float e_s = alg_package_.imu_data.value().east_velocity;
        float speed = alg_package_.imu_data.value().speed;
        alg_package_.in.current_speed = speed;

        //---------------------1、航速最优测试，只变航速-------------------------------------
        // 测试控制算法
        // speed = 10.0; // 模拟的航速  节
        // 20250822 田鸿宇 新算法用到  船舶  舵角参数
        // 船舶当前舵角
        // double current_rudder = -15.0;

        // alg_package_.in.current_speed = speed;
        // alg_package_.in.current_rudder = current_rudder;
        //---------------------1、航速最优测试，只变航速-------------------------------------


        alg_package_.in.pitch_current = alg_package_.imu_data.value().pitch;
        alg_package_.in.heel_current = alg_package_.imu_data.value().roll;

        alg_package_.in.left_current = thetaToY(monitor_pack_.motor_state[config_info_.left_motor[0]].plate);
        alg_package_.in.right_current = thetaToY(monitor_pack_.motor_state[config_info_.right_motor[0]].plate);

        alg_package_.in.current_RPM = alg_package_.imu_data.value().rpm;
        alg_package_.in.current_right_RPM = alg_package_.imu_data.value().right_rpm;
        alg_package_.in.current_left_RPM = alg_package_.imu_data.value().left_rpm;
        alg_package_.in.current_rudder = alg_package_.imu_data.value().rudder;
        alg_package_.in.max_extension = safe_ext_.getMaxExtensionRatio(speed) * config_info_.max_ext;


        AINFO << "-------speed--------------"<<speed;
        AINFO << "-------max_extension--------------"<<alg_package_.in.max_extension;

        //---------------------2、纵倾/摇最优数据--------------------------------------
        // 20250822 田鸿宇
        // 纵倾/摇最优
        // int speed_int = (int)speed;
        // // 左侧伸出量
        // alg_package_.in.pitch_current = simulation_angle(std::max(alg_package_.in.left_current, alg_package_.in.right_current));
        // //---------------------3、横倾/摇最优数据--------------------------------------
        // // 将最大值赋值给函数
        // if (alg_package_.in.left_current > alg_package_.in.right_current)
        //     alg_package_.in.heel_current  = simulation_angle(alg_package_.in.left_current);
        // else
        //  alg_package_.in.heel_current  = simulation_angle(alg_package_.in.right_current);

        // if (alg_package_.in.heel_current.has_value()) {
        // AINFO << "========横摇数据：" << alg_package_.in.heel_current.value() << "=============";
        // } 
        // else {
        // AINFO << "========横摇数据：无数据=============";
        // }



        AINFO << "send data to alg";
        alg_processor_->add_data(alg_package_.in);
        alg_package_.motor_data.reset();
        alg_package_.imu_data.reset();
    }  
}

/**
 * @brief 执行算法输出：仅当算法模式与当前自动模式一致时，
 *        将左右目标伸出量转换为电机角度并下发
 * @param res 算法结果（模式 + 左右目标伸出量）
 */
void Controller::excuteAlgCmd(const AlgResult& res) {
    // 判断当前模式是否为自动模式及当前自动模式是否和res中自动模式相同，是的话控制 moter_ctrl执行对应命令，不是的话return
    if (res.mode != auto_mode_)
        return;
    //传入截流板伸出量（mm） 转换为电机转动角度
    double theta1 = yToTheta(res.new_left);
    double theta2 = yToTheta(res.new_right);
    ctrl_motor(theta1,theta2);
}

// ==================== 安全处理与电机执行 ====================

/**
 * @brief 电机故障安全处理：存在需停机故障时停止全部电机（stop_required）；
 *        存在 118（初始位置未回零）时下发回零指令（home_required）；否则保持运行
 * @note 判断依据为监控层实时汇总标志，不受多故障码轮询上报影响
 */
void Controller::tryHandleError() {
    // 电机故障
    // 注意：alarm_code 为多故障轮询上报值（每个故障码持续3秒轮换），
    // 停机/回零判断使用实时汇总标志 stop_required/home_required，
    // 避免故障码轮换过程中电机出现启停振荡
    bool need_stop = false;
    bool need_home = false;
    for (auto& item : monitor_pack_.motor_state) {
        // AWARN <<"错误码"<< item.first << " " << item.second.alarm_code ;
        if (item.second.stop_required) {
            // 严重报警，停止电机
            need_stop = true;
        }
        if (item.second.home_required) {
            need_home = true;
        }
    }

    if (need_home) {
        // 控制电机回零
        AERROR << "控制电机回零";
        ctrl_motor(0, 0);
    }

    if (need_stop) {
        for (auto& item : monitor_pack_.motor_state) {
            motor_ctrl_->stopMotor(item.first);
        }
    } else {
        motor_ctrl_->keepRunning();
    }
}

/**
 * @brief 按左/右分组将目标角度下发到对应电机（参数为空的侧不下发）
 * @param left  左侧目标角度（°，空表示不下发）
 * @param right 右侧目标角度（°，空表示不下发）
 */
void Controller::ctrl_motor(std::optional<float> left, std::optional<float> right) {
    if (left.has_value()) {
        for(auto& id : config_info_.left_motor) {
            AINFO<<"==============左板控制的电机id："<<id<<"==========转动角度："<<left.value();
            motor_ctrl_->control_motor(MotorController::Command::POSITION_MODE_TARGET, id, left.value());
        }   
    }
    if (right.has_value()) {
        for(auto& id : config_info_.right_motor) {
             AINFO<<"==============右边控制的电机id："<<id<<"==========转动角度："<<right.value();
            motor_ctrl_->control_motor(MotorController::Command::POSITION_MODE_TARGET, id, right.value());
        }   
    }
    
}
// 正函数：由角度θ计算位移y
// 参数theta_deg: 曲柄转角（角度制）
// 返回：截流板伸出量
/**
 * @brief 正解：曲柄转角（°）→ 截流板伸出量 y = a + b·sin(θ - x_min)
 * @param theta_deg 曲柄转角（°）
 * @return 截流板伸出量
 */
double Controller::thetaToY(double theta_deg){
     // 角度转弧度
    double theta_rad = theta_deg * DEG_TO_RAD;
    // 计算参数值
    double param = (theta_deg + config_info_.ext2deg.x_min) * DEG_TO_RAD;
    // 应用公式 y = 15√3 + 30sin(θ-60°)
    double result = config_info_.ext2deg.a + config_info_.ext2deg.b * std::sin(param);
    AINFO << "t2y " << theta_deg << " - " << result;
    return result;
}

// 反函数：由位移y反推角度θ
// 参数y: 截流板伸出量
// 返回：曲柄转角（角度制）
/**
 * @brief 反解：截流板伸出量 → 曲柄转角（°），结果限幅到 [0, x_max-x_min]
 * @param y 截流板伸出量
 * @return 曲柄转角（°）
 */
double Controller::yToTheta(double y) {
    // 反函数公式：θ = arcsin((y - 15√3)/30) + 60°
    double ratio = (y - config_info_.ext2deg.a) / config_info_.ext2deg.b;
    // 角度结果
    double result_deg = std::asin(ratio) * RAD_TO_DEG - config_info_.ext2deg.x_min;
    if (result_deg < 0) {
        result_deg = 0;
    } else if (result_deg > config_info_.ext2deg.x_max - config_info_.ext2deg.x_min - 0) {
        result_deg = config_info_.ext2deg.x_max - config_info_.ext2deg.x_min - 0;
    }
    AINFO << "y2t " << y << " - " << result_deg;
    return result_deg;
}

// 初始化CSV文件
// ==================== 数据记录（CSV） ====================

/**
 * @brief 初始化运行数据 CSV：创建 data 目录，按时间戳命名并写入表头
 */
void Controller::initCSVFile() {
    namespace fs = std::filesystem;

    // 创建data目录
    fs::path data_dir = fs::current_path() / "data";
    if (!fs::exists(data_dir)) {
        fs::create_directory(data_dir);
        AINFO << "Created data directory: " << data_dir;
    }

    // 生成带时间戳的文件名
    auto now = std::chrono::system_clock::now();
    auto now_c = std::chrono::system_clock::to_time_t(now);
    std::tm local_tm;
    localtime_r(&now_c, &local_tm);

    std::stringstream ss;
    ss << "data_" << std::put_time(&local_tm, "%Y%m%d_%H%M%S") << ".csv";
    csv_filename_ = ss.str();

    // 打开CSV文件
    csv_file_.open(data_dir / csv_filename_, std::ios::out | std::ios::trunc);
    if (!csv_file_.is_open()) {
        AERROR << "Failed to open CSV file: " << data_dir / csv_filename_;
        return;
    }

    // 写入表头
    csv_file_ << "时间戳(ms),航速(kn),纵倾角(°),横倾角(°),经度(°),纬度(°),左侧截流板伸缩量(mm),右侧截流板伸缩量(mm),左主机转速(rpm),右主机转速(rpm),左主机挡位,右主机挡位" << std::endl;
    AINFO << "Initialized CSV file: " << data_dir / csv_filename_;
}

// 写入CSV数据
/**
 * @brief 将当前航速/姿态/截流板伸出量/主机转速挡位追加写入 CSV；
 *        文件超过 10MB 时自动关闭并重新创建
 */
void Controller::writeCSVData() {
    static size_t file_size = 0;
    std::lock_guard<std::mutex> l(csv_mutex_);

    if (!csv_file_.is_open()) {
        AERROR << "CSV file is not open, skipping write.";
        return;
    }

    // 获取当前时间戳（毫秒）
    auto now = std::chrono::system_clock::now();
    auto now_ms = std::chrono::time_point_cast<std::chrono::milliseconds>(now);
    auto timestamp = now_ms.time_since_epoch().count();

    // 数据来源：从alg_package_或monitor_pack_中获取
    float speed = 0.0;
    float pitch = 0.0;
    float roll = 0.0;
    double longitude = 0.0;
    double latitude = 0.0;
    double left_extension = 0.0;
    double right_extension = 0.0;
    float left_rpm = 0.0; //左侧主机转速
    float right_rpm = 0.0; //右侧主机转速
    int left_gear = 0.0; //左侧主机挡位
    int right_gear = 0.0; //右侧主机挡位

    // 从monitor_pack_获取数据
    {
        std::lock_guard<std::mutex> l(data_mutex_);
        speed = monitor_pack_.imu_state.speed;
        pitch = monitor_pack_.imu_state.pitch;
        roll = monitor_pack_.imu_state.roll;


        longitude = monitor_pack_.imu_state.longitude;
        latitude = monitor_pack_.imu_state.latitude;

        // 获取左侧截流板伸缩量
        if (monitor_pack_.motor_state.count(config_info_.left_motor[0]) > 0) {
            left_extension = thetaToY(monitor_pack_.motor_state[config_info_.left_motor[0]].plate);
        }

        // 获取右侧截流板伸缩量
        if (monitor_pack_.motor_state.count(config_info_.right_motor[0]) > 0) {
            right_extension = thetaToY(monitor_pack_.motor_state[config_info_.right_motor[0]].plate);
        }
        
        left_rpm = monitor_pack_.imu_state.left_rpm;
        right_rpm = monitor_pack_.imu_state.right_rpm;
        left_gear = monitor_pack_.imu_state.left_gear;
        right_gear = monitor_pack_.imu_state.right_gear;
    }

    // 写入数据
    csv_file_ << timestamp << ","
              << speed << ","
              << pitch << ","
              << roll << ","
              << std::fixed << std::setprecision(8) << longitude << ","
              << std::fixed << std::setprecision(8) << latitude << ","
              << left_extension << ","
              << right_extension << ","
              << left_rpm << ","
              << right_rpm << ","
              << left_gear << ","
              << right_gear << std::endl;

    // 刷新缓冲区，确保数据及时写入
    csv_file_.flush();

    file_size += 110;

    if (file_size > 10 * 1024 * 1024) {
        csv_file_.close();
        file_size = 0;
        initCSVFile();
    }
}

/**
 * @brief 关闭当前 CSV 文件
 */
void Controller::closeCSVFile() {
    std::lock_guard<std::mutex> l(csv_mutex_);

    if (csv_file_.is_open()) {
        csv_file_.close();
        AINFO << "Closed CSV file: " << csv_filename_;
    }
}
