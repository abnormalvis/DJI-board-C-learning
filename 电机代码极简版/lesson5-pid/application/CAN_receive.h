/**
 * @file    CAN_receive.h
 * @brief   CAN通信接收模块和PID控制算法头文件
 * @details 包含电机控制、CAN通信、PID算法相关的数据结构定义和函数声明
 * @date    2024-09-15
 */

#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "struct_typedef.h"

#define CHASSIS_CAN hcan1  ///< 底盘CAN总线句柄定义

/**
 * @brief CAN消息ID枚举定义
 * @note  定义了系统中所有电机的CAN通信ID
 */
typedef enum
{
  CAN_CHASSIS_ALL_ID = 0x200,    ///< 底盘电机控制ID (同时控制4个电机)
  CAN_3508_M1_ID = 0x201,        ///< M3508电机1反馈ID
  CAN_3508_M2_ID = 0x202,        ///< M3508电机2反馈ID  
  CAN_3508_M3_ID = 0x203,        ///< M3508电机3反馈ID
  CAN_3508_M4_ID = 0x204,        ///< M3508电机4反馈ID

  CAN_YAW_MOTOR_ID = 0x205,      ///< 云台YAW轴电机反馈ID
  CAN_PIT_MOTOR_ID = 0x206,      ///< 云台PITCH轴电机反馈ID
  CAN_TRIGGER_MOTOR_ID = 0x207,  ///< 拨弹轮电机反馈ID
  CAN_GIMBAL_ALL_ID = 0x1FF,     ///< 云台电机控制ID

} can_msg_id_e;

/**
 * @brief 电机测量数据结构体
 * @note  存储从电机反馈的所有测量数据
 */
typedef struct
{
  uint16_t ecd;           ///< 电机编码器原始值 (0-8191)
  int16_t speed_rpm;      ///< 电机转速 (单位: RPM)
  int16_t given_current;  ///< 电机实际电流 (单位: mA)
  uint8_t temperate;      ///< 电机温度 (单位: 摄氏度)
  int16_t last_ecd;       ///< 上一次编码器值 (用于计算转向)
  int16_t ecd_count;      ///< 编码器圈数计数 (用于多圈绝对角度计算)
  fp32 angle;             ///< 电机绝对角度 (单位: 弧度)

} motor_measure_t;

/* 全局变量声明 */
extern int a;
extern uint8_t system_init_flag;
extern uint32_t system_time_ms;

/* 函数声明 */
extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);

#endif

/*=============================================================================
                               PID控制器模块
  说明: 为了方便，将PID控制算法集成在CAN接收模块中
=============================================================================*/
#ifndef PID_H
#define PID_H
#include "main.h"
#include "struct_typedef.h"

/**
 * @brief PID控制模式枚举
 */
enum PID_MODE
{
  PID_POSITION = 0,  ///< 位置式PID
  PID_DELTA          ///< 增量式PID
};

/**
 * @brief PID控制器数据结构
 * @note  包含PID算法所需的所有参数和缓冲区
 */
typedef struct
{
  uint8_t mode;    ///< PID工作模式 (PID_POSITION/PID_DELTA)
  
  /* PID三个基本参数 */
  fp32 Kp;         ///< 比例系数
  fp32 Ki;         ///< 积分系数  
  fp32 Kd;         ///< 微分系数

  /* 输出限制参数 */
  fp32 max_out;    ///< 最大输出限制
  fp32 max_iout;   ///< 最大积分输出限制

  /* 设定值和反馈值 */
  fp32 set;        ///< 设定目标值
  fp32 fdb;        ///< 反馈实际值

  /* 输出项 */
  fp32 out;        ///< PID总输出
  fp32 Pout;       ///< 比例项输出
  fp32 Iout;       ///< 积分项输出  
  fp32 Dout;       ///< 微分项输出
  
  /* 历史数据缓冲区 */
  fp32 Dbuf[3];    ///< 微分项缓冲区 [0]最新 [1]上次 [2]上上次
  fp32 error[3];   ///< 误差项缓冲区 [0]最新 [1]上次 [2]上上次

} pid_type_def;

/* PID相关函数声明 */
extern void PID_init(pid_type_def *pid, uint8_t mode, const fp32 PID[3], fp32 max_out, fp32 max_iout);
extern fp32 PID_calc(pid_type_def *pid, fp32 ref, fp32 set);
extern void PID_clear(pid_type_def *pid);
extern void PID_motor_init(void);
extern void PIDrealize(void);
extern void get_motor_debug_info(uint8_t motor_id);

/**
 * @brief 工程师机器人状态枚举
 * @note  定义机器人的不同工作模式
 */
typedef enum
{
  init_mode,     ///< 初始化模式
  boss_mode,     ///< BOSS模式 
  chassis_mode,  ///< 底盘模式

} enginer_boss_state;

/**
 * @brief 电机目标控制数据结构
 * @note  存储每个电机的目标控制参数
 */
typedef struct
{
  fp32 targetspeed;      ///< 目标速度 (RPM)
  fp32 targetangle;      ///< 目标角度 (弧度)
  int16_t targetcurrent; ///< 目标电流 (mA)

} storedate_t;

/*=============================================================================
                              M3508电机参数定义
=============================================================================*/
/**
 * M3508电机规格参数:
 * - 减速比: 19:1
 * - 编码器分辨率: 8192 (0-8191)
 * - 机械角度范围: 0-8191对应一圈
 * 
 * 角度转换系数计算:
 * 输出轴转一圈对应的弧度 = 2π
 * 编码器转一圈 = 8192个脉冲  
 * 减速比 = 19:1
 * 所以: 1个编码器脉冲对应的输出轴角度 = (2π)/(19×8191) ≈ 0.00004037284 弧度
 */
#define MOTOR_ECD_TO_ANGLE_3508 0.00004037284f      ///< M3508编码器值转换为弧度的系数
#define MOTOR_ECD_TO_ANGLE_3508watch 0.0174532922f  ///< 度转弧度系数 (π/180)
/*=============================================================================
                            M3508电机PID参数配置
=============================================================================*/

/* M3508电机速度环PID参数 (内环，快速响应) */
#define M3508_MOTOR_SPEED_PID_KP 10.0f          ///< 速度环比例系数
#define M3508_MOTOR_SPEED_PID_KI 1.0f           ///< 速度环积分系数
#define M3508_MOTOR_SPEED_PID_KD 0.0f           ///< 速度环微分系数
#define M3508_MOTOR_SPEED_PID_MAX_OUT 16000.0f  ///< 速度环最大输出电流 (mA)
#define M3508_MOTOR_SPEED_PID_MAX_IOUT 2000.0f  ///< 速度环最大积分输出 (mA)

/* M3508电机角度环PID参数 (外环，精度控制) */
#define M3508_MOTOR_POSITION_PID_KP 1000.0f     ///< 角度环比例系数
#define M3508_MOTOR_POSITION_PID_KI 2.0f        ///< 角度环积分系数
#define M3508_MOTOR_POSITION_PID_KD 0.0f        ///< 角度环微分系数
#define M3508_MOTOR_POSITION_PID_MAX_OUT 1500.0f  ///< 角度环最大输出速度 (RPM)
#define M3508_MOTOR_POSITION_PID_MAX_IOUT 400.0f  ///< 角度环最大积分输出 (RPM)

/*=============================================================================
                              外部变量声明
=============================================================================*/

/* 电机控制相关变量的外部声明 */
extern storedate_t boss3508_motor_target[5];   ///< M3508电机目标值存储数组
extern motor_measure_t boss360angle3508[5];    ///< M3508电机实时角度监控数组  
extern motor_measure_t boss3508[5];            ///< M3508电机测量数据存储数组

/* PID控制器变量的外部声明 */
extern pid_type_def SPEED_3508PID[5];  ///< M3508电机速度环PID控制器数组
extern pid_type_def ANGLE_3508PID[5];  ///< M3508电机角度环PID控制器数组
extern pid_type_def SPEED_2006PID[5];  ///< M2006电机速度环PID控制器数组
extern pid_type_def ANGLE_2006PID[5];  ///< M2006电机角度环PID控制器数组
extern pid_type_def SPEED_6020PID[5];  ///< GM6020电机速度环PID控制器数组
extern pid_type_def ANGLE_6020PID[5];  ///< GM6020电机角度环PID控制器数组

/* 系统控制相关变量 */
extern int a;                          ///< 电机目标角度变量
extern uint8_t system_init_flag;       ///< 系统初始化完成标志位
extern uint32_t system_time_ms;        ///< 系统运行时间计数器

#endif
