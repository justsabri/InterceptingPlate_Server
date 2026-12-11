/**
 * @file    pc.cpp
 * @brief   Linux 工控板运行状态采集（CPU 使用率/温度/电压、内存与磁盘占用）
 */

#include "pc.h"
#include <fstream>
#include <sstream>
#include <sys/statvfs.h>
#include <filesystem>
#include "log.h"
/**
 * @brief 构造函数：初始化 CPU 采样缓存
 */
LinuxPc::LinuxPc() {
    // 初始化CPU数据
    lastCPUData = {0, 0, 0, 0};
}

/**
 * @brief 读取文本文件全部内容，失败返回空字符串
 */
std::string LinuxPc::readFile(const std::string& path) {
    std::ifstream file(path);
    return file ? std::string(std::istreambuf_iterator<char>(file),
                             std::istreambuf_iterator<char>()) : "";
}

/**
 * @brief 获取 CPU 温度（℃），raw 为毫摄氏度；失败返回 -273.15
 */
float LinuxPc::getCPUTemperature() {
    // 尝试不同温度传感器路径
    const std::vector<std::string> paths = {
        // "/sys/class/thermal/thermal_zone0/temp",
	"/sys/devices/platform/PHYT0008:00/PHYT000D:00/hwmon/hwmon0/temp2_input",
    };

    for (const auto& path : paths) {
        std::string content = readFile(path);
        if (!content.empty()) {
            try {
                // 转换为摄氏度
                return std::stof(content) / 1000.0f;
            } catch (...) {
                continue;
            }
        }
    }
    return -273.15f; // 绝对零度表示错误
}

/**
 * @brief 获取板卡供电电压（V），按 raw/1024×1.8V×21 换算；失败返回 -1.0
 */
double LinuxPc::getCPUVotage() {
    // 电压通常从/sys文件系统获取
    const std::string path = "/sys/bus/iio/devices/iio:device0/in_voltage4_raw";
    std::ifstream file(path);
       // 读取原始值
    int raw_value;
    file >> raw_value;
    // AERROR << "===============原始电压："<<raw_value;
    if (raw_value)
    {
        double current_voltage = (static_cast<double>(raw_value) / 1024.0)*1.8*21.0;
        // AERROR <<"==============计算电压"<<current_voltage;
        return current_voltage;
    }
    
    return -1.0; // 错误值
}

/**
 * @brief 获取内存占用率（%），基于 /proc/meminfo 的 MemAvailable/MemTotal
 */
float LinuxPc::getMemoryUsage() {
    std::ifstream file("/proc/meminfo");
    if (!file) return -1.0f;

    long total = -1, available = -1;
    std::string line;

    while (getline(file, line)) {
        std::istringstream iss(line);
        std::string key;
        long value;
        iss >> key >> value;
        
        if (key == "MemTotal:") total = value;
        else if (key == "MemAvailable:") available = value;
        
        if (total != -1 && available != -1) break;
    }

    if (total <= 0 || available < 0) return -1.0f;
    return 100.0f * (1.0f - static_cast<float>(available) / total);
}

/**
 * @brief 获取指定路径所在磁盘的占用率（%），基于 statvfs；失败返回 -1.0
 */
float LinuxPc::getDiskUsage(const std::string& path) {
    struct statvfs stats;
    if (statvfs(path.c_str(), &stats) != 0) return -1.0f;
    
    const auto total = static_cast<float>(stats.f_blocks * stats.f_frsize);
    const auto free = static_cast<float>(stats.f_bfree * stats.f_frsize);
    
    return total > 0 ? 100.0f * (1.0f - free / total) : -1.0f;
}

/**
 * @brief 获取 CPU 总使用率（%），基于 /proc/stat 两次采样的 non-idle 占比
 */
float LinuxPc::getCPUUsage() {
    std::ifstream file("/proc/stat");
    if (!file) return -1.0f;

    std::string line;
    getline(file, line); // 读取第一行（总CPU数据）
    std::istringstream iss(line);
    
    std::string cpuLabel;
    unsigned long long user, nice, system, idle;
    iss >> cpuLabel >> user >> nice >> system >> idle;
    
    if (firstCPURun) {
        lastCPUData = {user, nice, system, idle};
        firstCPURun = false;
        return 0.0f;
    }
    
    // 计算两次采样的差值
    const unsigned long long totalDiff = 
        (user + nice + system + idle) - 
        (lastCPUData.user + lastCPUData.nice + lastCPUData.system + lastCPUData.idle);
    
    const unsigned long long idleDiff = idle - lastCPUData.idle;
    lastCPUData = {user, nice, system, idle};
    
    return totalDiff > 0 ? 100.0f * (1.0f - static_cast<float>(idleDiff) / totalDiff) : 0.0f;
}
