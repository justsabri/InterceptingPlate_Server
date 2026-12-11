/**
 * @file    motor_controller.cpp
 * @brief   电机控制指令封装实现
 *
 * 将上层控制指令（位置模式目标、加速度/速度/位置限位、位置偏移、波特率）
 * 以及急停/恢复操作统一封装为 MotorParser 的 CAN 命令下发，
 * 并以 allow_ctrl_ 标志实现故障停机期间的控制封锁。
 */
#include "motor_controller.h"
#include "log.h"
/**
 * @brief 执行一条电机控制命令
 * @param cmd    命令类型（位置模式目标/加速度/速度/位置限位/偏移/波特率）
 * @param can_id 目标电机 CAN ID
 * @param value  命令参数：位置/速度/位置类为 double，加速度/偏移/波特率为 int32
 * @note allow_ctrl_ 为 false（急停状态）时直接丢弃命令；加锁保证线程安全
 */
void MotorController::control_motor(Command cmd, int can_id, std::variant<double, int32_t> value){
    AINFO<<"=============================="<<allow_ctrl_;
    if (!allow_ctrl_) {

        return;
    }
    std::lock_guard<std::mutex> lock(mtx_);
    // min_reverse_position = 100000;
    // max_forward_positon = min_reverse_position + 2202738;
    switch(cmd) {
        case Command::POSITION_MODE_TARGET:
            {
                auto ptr = std::get_if<double>(&value);
                //判断目标位置是否越位
                AINFO << "canid " << can_id << " " << *ptr;
                MotorParser::getInstance().setPositionModeAndTarget(*ptr, can_id);
                // if(*ptr > min_reverse_position || *ptr < max_forward_positon ){
                // MotorParser::getInstance().setPositionModeAndTarget(*ptr, can_id);}
                break;
            }

        case Command::MAX_FORWARD_ACC:
            {
                auto ptr = std::get_if<int32_t>(&value);
                MotorParser::getInstance().setMaxForwardAcceleration(*ptr, can_id);
                break;
            }

        case Command::MIN_REVERSE_ACC:
            {
                auto ptr = std::get_if<int32_t>(&value);
                MotorParser::getInstance().setMinReverseAcceleration(*ptr, can_id);
                break;
            }

        case Command::MAX_FORWARD_SPEED:
            {
                auto ptr = std::get_if<double>(&value);
                MotorParser::getInstance().setMaxForwardSpeed(*ptr, can_id);
                break;
            }

        case Command::MIN_REVERSE_SPEED:
            {
                auto ptr = std::get_if<double>(&value);
                MotorParser::getInstance().setMinReverseSpeed(*ptr, can_id);
                break;
            }

        case Command::MAX_FORWARD_POS:
            {
                auto ptr = std::get_if<double>(&value);
                MotorParser::getInstance().setMaxForwardPosition(*ptr, can_id);
                break;
            }

        case Command::MIN_REVERSE_POS:
            {
                auto ptr = std::get_if<double>(&value);
                MotorParser::getInstance().setMinReversePosition(*ptr, can_id);
                break;
            }

        case Command::POSITION_OFFSET:
            {
                auto ptr = std::get_if<int32_t>(&value);
                MotorParser::getInstance().setPositionOffset(*ptr, can_id);
                break;
            }

        case Command::BAUD_RATE:
            {
                auto ptr = std::get_if<int32_t>(&value);
                MotorParser::getInstance().setBaud(*ptr, can_id);
                break;
            }

        default:
            AERROR << "Unknown command type";
    }
}

/**
 * @brief 紧急停止：置位禁止控制标志并向目标电机下发停止模式
 * @param can_id 目标电机 CAN ID
 */
void MotorController::stopMotor(int can_id) {
    allow_ctrl_ = false;
    MotorParser::getInstance().setStopMode(can_id);
}

/**
 * @brief 恢复正常运行：清除禁止控制标志（不主动下发运动指令，
 *        后续位置/速度命令方可继续下发）
 */
void MotorController::keepRunning() {
    if (!allow_ctrl_) {
        allow_ctrl_ = true;
    }
}
