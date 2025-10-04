/**
 * @file    CAN_receive.c
 * @brief   CAN通信接收模块和PID控制算法实现
 * @details 本文件包含了CAN总线通信、电机数据接收处理、PID控制算法等核心功能
 * @date    2024-09-15
 */

#include "CAN_receive.h"
#include "main.h"

/* 外部变量声明 */
extern CAN_HandleTypeDef hcan1;  ///< CAN1句柄，用于CAN总线通信

/* 全局变量定义 */
int a = 0;                     ///< 目标角度变量，用于设置电机转动的目标角度（单位：度）
uint8_t system_init_flag = 0;  ///< 系统初始化完成标志位
uint32_t system_time_ms = 0;   ///< 系统运行时间计数器（毫秒）

/*=============================================================================
                              电机控制相关变量
=============================================================================*/

/* M3508电机控制相关变量 */
storedate_t boss3508_motor_target[5];   ///< M3508电机目标值存储数组(目标速度/角度/电流)
motor_measure_t boss360angle3508[5];    ///< M3508电机实时角度监控数组(用于调试显示)
motor_measure_t boss3508[5];            ///< M3508电机测量数据存储数组

/* M3508电机PID控制器 (减速比19:1) */
pid_type_def SPEED_3508PID[5];  ///< M3508电机速度环PID控制器数组
pid_type_def ANGLE_3508PID[5];  ///< M3508电机角度环PID控制器数组

/* M2006电机PID控制器 (减速比36:1) */
pid_type_def SPEED_2006PID[5];  ///< M2006电机速度环PID控制器数组
pid_type_def ANGLE_2006PID[5];  ///< M2006电机角度环PID控制器数组

/* GM6020电机PID控制器 (无减速器，直驱) */
pid_type_def SPEED_6020PID[5];  ///< GM6020电机速度环PID控制器数组
pid_type_def ANGLE_6020PID[5];  ///< GM6020电机角度环PID控制器数组

/**
 * @brief  读取电机数据的宏定义
 * @param  ptr  指向电机测量数据结构体的指针
 * @param  data CAN接收到的8字节数据数组
 * @note   将CAN接收的原始数据解析为电机的各项参数
 *         数据格式: [编码器值高8位][编码器值低8位][速度高8位][速度低8位]
 *                  [电流高8位][电流低8位][温度][保留位]
 */
#define get_motor_measure(ptr, data)                                   \
    {                                                                  \
        (ptr)->last_ecd = (ptr)->ecd;                                  \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);           \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);     \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]); \
        (ptr)->temperate = (data)[6];                                  \
    }

/* 电机数据存储数组 */
motor_measure_t motor_chassis[7];  ///< 存储7个电机的测量数据，索引0-6对应不同的电机

/* CAN发送相关的静态变量 */
static CAN_TxHeaderTypeDef chassis_tx_message;  ///< CAN发送消息头结构体
static uint8_t chassis_can_send_data[8];        ///< CAN发送数据缓冲区，8字节

/**
 * @brief  CAN接收FIFO0消息中断回调函数
 * @param  hcan 指向CAN_HandleTypeDef结构的指针
 * @note   当CAN FIFO0接收到消息时，HAL库会自动调用此函数
 *         本函数负责解析接收到的电机反馈数据并存储到对应的数据结构中
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;  ///< CAN接收消息头
    uint8_t rx_data[8];             ///< CAN接收数据缓冲区

    /* 从CAN FIFO0获取接收到的消息 */
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

    /* 根据接收到的CAN ID判断是哪个电机发送的数据 */
    switch (rx_header.StdId)
    {
    case CAN_3508_M1_ID:      ///< 3508电机1 ID: 0x201
    case CAN_3508_M2_ID:      ///< 3508电机2 ID: 0x202  
    case CAN_3508_M3_ID:      ///< 3508电机3 ID: 0x203
    case CAN_3508_M4_ID:      ///< 3508电机4 ID: 0x204
    case CAN_YAW_MOTOR_ID:    ///< 云台YAW轴电机 ID: 0x205
    case CAN_PIT_MOTOR_ID:    ///< 云台PITCH轴电机 ID: 0x206
    case CAN_TRIGGER_MOTOR_ID: ///< 拨弹轮电机 ID: 0x207
    {
        static uint8_t i = 0;
        int16_t delta_ecd = 0;
        
        /* 计算电机索引：通过CAN ID减去第一个电机ID得到数组索引 */
        i = rx_header.StdId - CAN_3508_M1_ID;
        
        /* 解析并存储电机数据 */
        get_motor_measure(&motor_chassis[i], rx_data);
        
        /* 同步更新boss3508数组的数据 */
        boss3508[i].last_ecd = boss3508[i].ecd;
        boss3508[i].ecd = motor_chassis[i].ecd;
        boss3508[i].speed_rpm = motor_chassis[i].speed_rpm;
        boss3508[i].given_current = motor_chassis[i].given_current;
        boss3508[i].temperate = motor_chassis[i].temperate;
        
        /* 计算编码器变化量，处理跨零点情况 */
        delta_ecd = boss3508[i].ecd - boss3508[i].last_ecd;
        
        /* 处理编码器跨越8191->0或0->8191的情况 */
        if (delta_ecd > 4096)
        {
            boss3508[i].ecd_count--;  ///< 反向跨越
        }
        else if (delta_ecd < -4096)
        {
            boss3508[i].ecd_count++;  ///< 正向跨越  
        }
        
        break;
    }

    default:
    {
        /* 未知的CAN ID，不做处理 */
        break;
    }
    }
}

/**
 * @brief  向底盘电机发送控制指令
 * @param  motor1 电机1的目标电流值 (范围: -16384 ~ 16384)
 * @param  motor2 电机2的目标电流值 (范围: -16384 ~ 16384)
 * @param  motor3 电机3的目标电流值 (范围: -16384 ~ 16384)  
 * @param  motor4 电机4的目标电流值 (范围: -16384 ~ 16384)
 * @note   通过CAN总线向4个底盘电机同时发送电流控制指令
 *         发送ID为0x200，数据长度为8字节
 */
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;  ///< CAN发送邮箱

    /* 配置CAN发送消息头 */
    chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;  ///< 标准ID: 0x200 (底盘电机控制ID)
    chassis_tx_message.IDE = CAN_ID_STD;            ///< 使用标准帧
    chassis_tx_message.RTR = CAN_RTR_DATA;          ///< 数据帧
    chassis_tx_message.DLC = 0x08;                  ///< 数据长度: 8字节

    /* 将16位电流值拆分为高低8位并装入发送缓冲区 */
    chassis_can_send_data[0] = motor1 >> 8;  ///< 电机1电流高8位
    chassis_can_send_data[1] = motor1;       ///< 电机1电流低8位
    chassis_can_send_data[2] = motor2 >> 8;  ///< 电机2电流高8位
    chassis_can_send_data[3] = motor2;       ///< 电机2电流低8位
    chassis_can_send_data[4] = motor3 >> 8;  ///< 电机3电流高8位
    chassis_can_send_data[5] = motor3;       ///< 电机3电流低8位
    chassis_can_send_data[6] = motor4 >> 8;  ///< 电机4电流高8位
    chassis_can_send_data[7] = motor4;       ///< 电机4电流低8位

    /* 通过CAN总线发送控制指令 */
    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

/**
 * @brief  获取指定底盘电机的测量数据指针
 * @param  i 电机编号 (0~3对应电机1~4)
 * @return 返回指向电机测量数据结构的常量指针
 * @note   使用位与操作(&0x03)确保索引在0~3范围内，防止数组越界
 */
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return &motor_chassis[(i & 0x03)];
}

/*=============================================================================
                              PID控制算法模块
  说明: 为了方便，将PID控制算法直接集成在CAN接收文件中
=============================================================================*/
#include "main.h"
#include "struct_typedef.h"

/**
 * @brief  限制输入值的最大幅度的宏定义
 * @param  input 需要限制的输入值
 * @param  max   最大允许的绝对值
 * @note   将输入值限制在[-max, +max]范围内
 *         防止输出饱和，保护系统稳定性
 */
#define LimitMax(input, max)   \
    {                          \
        if (input > max)       \
        {                      \
            input = max;       \
        }                      \
        else if (input < -max) \
        {                      \
            input = -max;      \
        }                      \
    }

/**
 * @brief  初始化PID控制器
 * @param  pid      指向PID结构体的指针
 * @param  mode     PID模式 (PID_POSITION: 位置式PID, PID_DELTA: 增量式PID)
 * @param  PID      PID参数数组 [Kp, Ki, Kd]
 * @param  max_out  最大输出限制
 * @param  max_iout 最大积分输出限制
 * @note   对PID控制器的所有参数进行初始化设置
 */
void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout)
{
    if (pid == NULL || PID == NULL)
    {
        return;
    }
    pid->mode = mode;       ///< 设置PID工作模式
    pid->Kp = PID[0];       ///< 比例系数
    pid->Ki = PID[1];       ///< 积分系数  
    pid->Kd = PID[2];       ///< 微分系数
    pid->max_out = max_out;   ///< 设置最大输出限制
    pid->max_iout = max_iout; ///< 设置最大积分输出限制
    
    /* 清零所有缓冲区和输出变量 */
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;  ///< 微分项缓冲区
    pid->error[0] = pid->error[1] = pid->error[2] = pid->Pout = pid->Iout = pid->Dout = pid->out = 0.0f;  ///< 误差和输出项
}

/**
 * @brief  PID控制算法计算函数
 * @param  pid 指向PID结构体的指针
 * @param  ref 反馈值 (当前实际值)
 * @param  set 设定值 (目标值)
 * @return 返回PID计算后的输出值
 * @note   根据设定的PID模式执行位置式或增量式PID计算
 */
fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set)
{
    if (pid == NULL)
    {
        return 0.0f;
    }

    /* 更新误差历史记录 */
    pid->error[2] = pid->error[1];  ///< 上上次误差
    pid->error[1] = pid->error[0];  ///< 上次误差
    pid->set = set;                 ///< 当前设定值
    pid->fdb = ref;                 ///< 当前反馈值
    pid->error[0] = set - ref;      ///< 当前误差 = 设定值 - 反馈值
    /* 位置式PID算法 */
    if (pid->mode == PID_POSITION)
    {
        /* 比例项 P = Kp × e(k) */
        pid->Pout = pid->Kp * pid->error[0];
        
        /* 积分项 I += Ki × e(k) (累积积分) */
        pid->Iout += pid->Ki * pid->error[0];
        
        /* 微分项缓冲区更新 */
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        pid->Dbuf[0] = (pid->error[0] - pid->error[1]);  ///< 误差变化率
        
        /* 微分项 D = Kd × Δe(k) */
        pid->Dout = pid->Kd * pid->Dbuf[0];
        
        /* 限制积分项输出，防止积分饱和 */
        LimitMax(pid->Iout, pid->max_iout);
        
        /* 位置式PID输出 = P + I + D */
        pid->out = pid->Pout + pid->Iout + pid->Dout;
        
        /* 限制总输出 */
        LimitMax(pid->out, pid->max_out);
    }
    /* 增量式PID算法 */
    else if (pid->mode == PID_DELTA)
    {
        /* 比例项 ΔP = Kp × [e(k) - e(k-1)] */
        pid->Pout = pid->Kp * (pid->error[0] - pid->error[1]);
        
        /* 积分项 ΔI = Ki × e(k) */
        pid->Iout = pid->Ki * pid->error[0];
        
        /* 微分项缓冲区更新 */
        pid->Dbuf[2] = pid->Dbuf[1];
        pid->Dbuf[1] = pid->Dbuf[0];
        /* 微分项 ΔD = Kd × [e(k) - 2×e(k-1) + e(k-2)] */
        pid->Dbuf[0] = (pid->error[0] - 2.0f * pid->error[1] + pid->error[2]);
        pid->Dout = pid->Kd * pid->Dbuf[0];
        
        /* 增量式PID输出累加 Δu(k) = ΔP + ΔI + ΔD */
        pid->out += pid->Pout + pid->Iout + pid->Dout;
        
        /* 限制总输出 */
        LimitMax(pid->out, pid->max_out);
    }
    return pid->out;
}

/**
 * @brief  清除PID控制器的所有状态
 * @param  pid 指向PID结构体的指针
 * @note   将PID控制器的所有历史数据和输出清零，用于重新开始控制
 */
void PID_clear(pid_type_def *pid)
{
    if (pid == NULL)
    {
        return;
    }

    /* 清零误差历史 */
    pid->error[0] = pid->error[1] = pid->error[2] = 0.0f;
    
    /* 清零微分缓冲区 */
    pid->Dbuf[0] = pid->Dbuf[1] = pid->Dbuf[2] = 0.0f;
    
    /* 清零所有输出项 */
    pid->out = pid->Pout = pid->Iout = pid->Dout = 0.0f;
    
    /* 清零反馈值和设定值 */
    pid->fdb = pid->set = 0.0f;
}

/*=============================================================================
                              调试和辅助函数
=============================================================================*/

/**
 * @brief  获取电机调试信息
 * @param  motor_id 电机ID (1-4)
 * @note   用于调试时查看电机状态
 */
void get_motor_debug_info(uint8_t motor_id)
{
    if (motor_id > 4 || motor_id < 1) return;
    
    /* 这里可以通过串口输出调试信息，或者设置断点查看变量值 */
    /* 调试时可以观察以下变量:
     * - boss3508[motor_id].ecd: 当前编码器值
     * - boss3508[motor_id].angle: 当前角度(弧度)  
     * - boss360angle3508[motor_id].angle: 当前角度(度)
     * - boss3508_motor_target[motor_id].targetangle: 目标角度
     * - boss3508_motor_target[motor_id].targetspeed: 目标速度
     * - boss3508_motor_target[motor_id].targetcurrent: 目标电流
     */
}

/**
 * @brief  初始化所有电机的PID控制器
 * @note   为M3508电机配置角度环和速度环PID参数
 */
void PID_motor_init(void)
{
    /* M3508电机角度环PID参数 */
    const fp32 angle_pid[3] = {M3508_MOTOR_POSITION_PID_KP, M3508_MOTOR_POSITION_PID_KI, M3508_MOTOR_POSITION_PID_KD};
    
    /* M3508电机速度环PID参数 */
    const fp32 speed_pid[3] = {M3508_MOTOR_SPEED_PID_KP, M3508_MOTOR_SPEED_PID_KI, M3508_MOTOR_SPEED_PID_KD};
    
    /* 初始化电机1的PID控制器 */
    PID_init(&ANGLE_3508PID[1], PID_POSITION, angle_pid, M3508_MOTOR_POSITION_PID_MAX_OUT, M3508_MOTOR_POSITION_PID_MAX_IOUT);
    PID_init(&SPEED_3508PID[1], PID_POSITION, speed_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT);
    
    /* 初始化电机2的PID控制器 */  
    PID_init(&ANGLE_3508PID[2], PID_POSITION, angle_pid, M3508_MOTOR_POSITION_PID_MAX_OUT, M3508_MOTOR_POSITION_PID_MAX_IOUT);
    PID_init(&SPEED_3508PID[2], PID_POSITION, speed_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT);
    
    /* 初始化电机3的PID控制器 */
    PID_init(&ANGLE_3508PID[3], PID_POSITION, angle_pid, M3508_MOTOR_POSITION_PID_MAX_OUT, M3508_MOTOR_POSITION_PID_MAX_IOUT);
    PID_init(&SPEED_3508PID[3], PID_POSITION, speed_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT);
    
    /* 初始化电机4的PID控制器 */
    PID_init(&ANGLE_3508PID[4], PID_POSITION, angle_pid, M3508_MOTOR_POSITION_PID_MAX_OUT, M3508_MOTOR_POSITION_PID_MAX_IOUT);
    PID_init(&SPEED_3508PID[4], PID_POSITION, speed_pid, M3508_MOTOR_SPEED_PID_MAX_OUT, M3508_MOTOR_SPEED_PID_MAX_IOUT);
}

/**
 * @brief  电机PID闭环控制实现函数
 * @note   实现M3508电机的双环PID控制：角度环(外环) + 速度环(内环)
 *         
 *         控制流程:
 *         1. 目标角度(度) -> 角度环PID -> 目标速度(rpm)
 *         2. 目标速度(rpm) -> 速度环PID -> 目标电流(mA)
 *         3. 目标电流通过CAN总线发送给电机驱动器
 *         
 *         变量a: 全局目标角度变量，单位为度
 *               例如: a=90 表示电机转90度, a=360 表示电机转一整圈
 */
void PIDrealize(void)
{
    /* 角度转换和监控 (用于调试显示) */
    boss360angle3508[1].angle = (boss3508[1].angle) / (MOTOR_ECD_TO_ANGLE_3508watch);
    
    /* 目标角度转换: 将度数转换为弧度制 */
    boss3508_motor_target[1].targetangle = a * MOTOR_ECD_TO_ANGLE_3508watch;
    
    /* M3508电机实际角度计算 (考虑多圈累积) */
    /* 公式: 总角度 = (圈数 × 8191 + 当前编码值) × 转换系数 */
    boss3508[1].angle = ((boss3508[1].ecd_count * 8191 + boss3508[1].ecd) * MOTOR_ECD_TO_ANGLE_3508);
    
    /* 角度环PID计算: 输入实际角度和目标角度，输出目标速度 */
    boss3508_motor_target[1].targetspeed = PID_calc(&ANGLE_3508PID[1], boss3508[1].angle, boss3508_motor_target[1].targetangle);
    
    /* 速度环PID计算: 输入实际速度和目标速度，输出目标电流 */
    boss3508_motor_target[1].targetcurrent = PID_calc(&SPEED_3508PID[1], boss3508[1].speed_rpm, boss3508_motor_target[1].targetspeed);
}
