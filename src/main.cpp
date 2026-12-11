#include "WebSocketServer.h"
#include "ModbusTcpServer.h"
#include "ModbusRTUServer.h"
#include "TcpServer.h"
#include <log.h>
#include <cstdlib>
#include "controller.h"

#define SOFTWARE_VERSION "V2.01.00"
/**
 * @brief 程序主入口
 * 
 * 初始化日志系统，创建并启动WebSocket服务器。
 * 
 * @return 程序退出状态码：0表示正常退出，非0表示异常退出。
 */
int main() {
#ifdef WEBSOCKET_COMMUNICATION
    // 初始化日志系统，设置应用名称
    namespace fs = std::filesystem;
    fs::path log_path = fs::current_path() / "log";
    InitLog("WebSocketServer", log_path.string().c_str(), 10);
    AINFO<<"start system";
    try {
        // 创建事件总线
        EventBus event_bus;
        // 创建WebSocket服务器实例
	    WebSocketServer ws_server(event_bus);
        AERROR << "====================1";
	    // 创建controller实例
        Controller controller(event_bus);
	    AERROR << "====================2";
        // 启动 Controller，触发消息发送
        controller.start();
        AERROR << "====================3";
        // 启动 WebSocket 服务
        ws_server.run(8080);
        AERROR << "====================4";
        
    } catch (const std::exception & e) {
        // 捕获并记录未被处理的异常
        AERROR << "Fatal error: " << e.what();
        // 停止日志系统
        StopLog();
        return EXIT_FAILURE;
    }

    // 正常退出前停止日志系统
    StopLog();

#elif MODBUSTCP_COMMUNICATION
    // 初始化日志系统，设置应用名称
    namespace fs = std::filesystem;
    fs::path log_path = fs::current_path() / "log";
    InitLog("ModbusTcpServer", log_path.string().c_str(), 10);

    AINFO<<"start system";
    AINFO<<"software version: " << SOFTWARE_VERSION;
    try {
        // 创建事件总线
        EventBus event_bus;
        // 创建WebSocket服务器实例
	    ModbusServer ms_server(event_bus);
        AERROR << "====================1";
	    // 创建controller实例
        Controller controller(event_bus);
	    AERROR << "====================2";
        // 启动 Controller，触发消息发送
        controller.start();
        AERROR << "====================3";
        // 启动 modbus 服务
        ms_server.start(502);
        AERROR << "====================4";
        
    } catch (const std::exception & e) {
        // 捕获并记录未被处理的异常
        AERROR << "Fatal error: " << e.what();
        // 停止日志系统
        StopLog();
        return EXIT_FAILURE;
    }

    // 正常退出前停止日志系统
    StopLog();
#elif MODBUSRTU_COMMUNICATION
    // 初始化日志系统，设置应用名称
    namespace fs = std::filesystem;
    fs::path log_path = fs::current_path() / "log";
    InitLog("ModbusRTUServer", log_path.string().c_str(), 10);

    AINFO<<"start system";
    AINFO<<"software version: " << SOFTWARE_VERSION;
    try {
        // 创建事件总线
        EventBus event_bus;
        AINFO<< "main bus========" << &event_bus;
        // 创建WebSocket服务器实例
	    ModbusRTUServer server;
        AERROR << "====================1";
	    // 创建controller实例
        Controller controller(event_bus);
	    AERROR << "====================2";
        // 启动 Controller，触发消息发送
        controller.start();
        AERROR << "====================3";
        // 启动 modbus 服务
        if (!server.start("/dev/ttyCH9344USB0", 57600, 'N', 8, 1)) {
            AERROR << "无法启动Modbus RTU服务器";
            return -1;
        }
        AERROR << "====================4";
        
    } catch (const std::exception & e) {
        // 捕获并记录未被处理的异常
        AERROR << "Fatal error: " << e.what();
        // 停止日志系统
        StopLog();
        return EXIT_FAILURE;
    }

    // 正常退出前停止日志系统
    StopLog();
#elif TCP_COMMUNICATION
    // 初始化日志系统，设置应用名称
    namespace fs = std::filesystem;
    fs::path log_path = fs::current_path() / "log";
    InitLog("TcpServer", log_path.string().c_str(), 10);
    AINFO<<"start system";
    try {
        // 创建事件总线
        EventBus event_bus;
        // 创建WebSocket服务器实例
	    TcpServer tcp_server(event_bus);
        AERROR << "====================1";
	    // 创建controller实例
        Controller controller(event_bus);
	    AERROR << "====================2";
        // 启动 Controller，触发消息发送
        controller.start();
        AERROR << "====================3";
        // 启动 modbus 服务
        tcp_server.start(21000);
        AERROR << "====================4";
    } catch (const std::exception & e) {
        // 捕获并记录未被处理的异常
        AERROR << "Fatal error: " << e.what();
        // 停止日志系统
        StopLog();
        return EXIT_FAILURE;
    }

    // 正常退出前停止日志系统
    StopLog();
#endif
    return EXIT_SUCCESS;
}
