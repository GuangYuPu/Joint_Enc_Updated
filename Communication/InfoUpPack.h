#ifndef INFOUPPACK_H
#define INFOUPPACK_H

#include "stm32g4xx.h"
#include "main.h"

typedef struct {
    uint16_t motor_id;          // 电机ID
    char motor_number[20];     // 电机编号 (字符串)
    char motor_name[20];       // 电机名称
    char firmware_version[10]; // 固件版本
    char manufacture_date[12]; // 出厂时间
    float reduction_ratio;     // 减速比
    int32_t encoder_zero[2];   // 第一、第二编码器零点位置 (Pulse)
    // 预留扩展
    uint8_t reserved[32];
} DeviceInfo_t;

DeviceInfo_t device_info; // 实例化
//设备信息 (Device Information)


typedef struct {
    /* PID & 控制环参数 (对应“PID调参”页) */
    struct {
        float pos_kp, pos_ki, pos_kd; // 位置环
        float vel_kp, vel_ki, vel_kd; // 速度环
        float iq_kp, iq_ki, iq_kd;    // Q轴电流环
        float id_kp, id_ki, id_kd;    // D轴电流环
        float r_slope;                 // R(斜率)
        float t_filter;                // T(滤波)
    } pid_params;

    /* 限制参数 */
    struct {
        float voltage_limit;           // 电压限制 (V)
        float current_limit;           // 电流限制 (A)
        float velocity_limit;          // 速度限制 (RPM)
        float brake_start_duty;        // 抱闸启动占空比 (%)
        float brake_hold_duty;         // 抱闸维持占空比 (%)
    } limit_params;

    /* 保护参数 */
    struct {
        float over_voltage_prot;       // 过压保护电压 (V)
        float under_voltage_prot;      // 欠压保护电压 (V)
        float stall_time_limit;        // 堵转时间限制 (s)
        float over_voltage_sampling_r; // 过压采样电阻 (MΩ)
        uint8_t brake_function_enable; // 抱闸刹车功能选择 (0/1)
    } protect_params;

    /* 规划参数 */
    struct {
        float pos_max_angle;           // 最大正角度 (Deg)
        float pos_min_angle;           // 最小负角度 (Deg)
        float pos_max_acc;             // 位置规划最大加速度 (Dps/s)
        float pos_max_dec;             // 位置规划最大减速度 (Dps/s)
        float pos_max_vel;             // 位置规划最大速度 (RPM)
        float vel_max_acc;             // 速度规划最大加速度 (Dps/s)
        float vel_max_dec;             // 速度规划最大减速度 (Dps/s)
    } motion_params;

    /* 电机特性参数 */
    struct {
        float phase_current_limit;     // 最大相电流限制 (A)
        float stall_current_limit;     // 堵转电流限制 (A)
        float over_temp_prot;          // 过温保护温度 (°C)
        float over_temp_recover;       // 过温恢复温度 (°C)
        float max_velocity;            // 最大转速 (RPM)
        float rated_velocity;          // 额定转速 (RPM)
        uint8_t can_filter_enable;     // CAN滤波器使能 (0/1)
    } motor_params;

} ControlParams_t;

ControlParams_t ctrl_params; // 实例化
//控制参数 (Control Parameters)



typedef struct {
    uint8_t work_mode;         // 工作模式：0-位置，1-速度，2-电流，3-往复...
    union {
        float target_position; // 目标位置 (Deg)
        float target_velocity; // 目标速度 (RPM)
        float target_current;  // 目标电流 (A)
    } target;
    
    // 往复运动参数
    struct {
        float pos1, pos2;      // 目标位置1, 2 (Deg)
        float vel1, vel2;      // 运行速度1, 2 (RPM)
        uint32_t time1, time2; // 运行时间1, 2 (ms)
    } reciprocating;

    // 控制命令标志位
    struct {
        uint8_t motor_start : 1;  // 启动电机命令
        uint8_t motor_stop  : 1;  // 停止电机命令
        uint8_t motor_reset : 1;  // 复位命令
        uint8_t : 5;              // 保留位
    } cmd;
} MotorCommand_t;

MotorCommand_t motor_cmd; // 实例化
//运行指令与目标 (Command)

typedef struct {
    /* 状态显示 */
    float position;         // 位置 (Deg)
    float velocity;         // 速度 (RPM)
    float bus_voltage;      // 母线电压 (V)
    float vd, vq;           // D/Q轴电压 (V)
    float id, iq;           // D/Q轴电流 (A)
    float motor_temp;       // 电机温度 (°C)
    float board_temp;       // 板载器件温度 (°C)
    uint16_t motor_state;   // 电机状态字 (包含错误码等信息)
    
    /* 以下可用于曲线显示，可根据通讯带宽决定上传频率 */
    // float current_waveform; // 电流波形
    // float velocity_waveform; // 速度波形
    // float position_waveform; // 位置波形
    
} RealtimeStatus_t;

RealtimeStatus_t rt_status; // 实例化
//实时状态 (Realtime Status)


typedef struct {
    uint8_t com_id;                 // 当前通讯ID
    uint8_t is_connected;           // 连接状态标志
    ControlParams_t params_default; // 默认参数备份
    // 您可以在此添加校验和、参数版本号等
    uint32_t params_crc;
    uint16_t params_version;
} SystemManager_t;

SystemManager_t sys_mgr;
//全局管理与通讯变量



#endif
