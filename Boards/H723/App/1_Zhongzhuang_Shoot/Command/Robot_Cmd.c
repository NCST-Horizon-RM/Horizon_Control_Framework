//
// Created by CaoKangqi on 2026/6/23.
//
#include "Robot_Cmd.h"
#include "Robot_Config.h"
#include "System_State.h"
#include "DBUS.h"
#include "Aim_Vision.h"
#include "All_define.h"
#include "BSP_UART.h"
#include "Horizon_MATH.h"
#include "DualBoard_Frame.h"
#include "Referee.h"
#include "usart.h"
#include "VT13.h"
#include "IMU_Task.h"
#include <math.h>

#define FRICTION_MAX_RPM       6500.0f
#define FRICTION_RAMP_STEP     1.7f    //摩擦轮缓启动时长

#define RC_ROCKER_XY_COEF      0.004f  // 摇杆控制平移的增益
#define RC_ROCKER_VW_COEF      0.02f   // 摇杆控制自旋的增益
#define RC_PITCH_COEF          0.0003f
#define RC_YAW_COEF            0.0005f

#define VISION_YAW_FF_MAX      1.0f  // Yaw 速度前馈限幅，rad/s

#define KB_WASD_COEF           330.0f    // 键盘 WASD 速度增益
#define KB_VW_COEF             660.0f
#define MOUSE_PITCH_COEF       0.12f
#define MOUSE_YAW_COEF         0.08f
#define KB_YAW_COEF            2.0f

#define YAW_ZERO               5100
// --- 本地静态内存缓存 ---

Chassis_Cmd_t chassis_cmd = {0};
Gimbal_Cmd_t gimbal_cmd = {0};
Shoot_Cmd_t shoot_cmd = {0};
static Vision_Recv_t vision_fire_frame = {0};

static volatile bool vision_fire_pending = false;
volatile float vision_yaw_ff_gain = 1.0f;//0.125

//双板通讯
G2C_t g2c;
#if USART10_VISION_ENABLED
static Vision_Send_t vision_Send;
static uint8_t vision_buf[VISION_SEND_LEN] __attribute__((section(".RAM_D2")));
#endif
// --- 私有函数声明 ---
static void Cmd_Handle_Safe_Mode(void);
static void Cmd_Update_Remote_Ctrl(void);
static void Cmd_Update_Mouse_Key(void);
static void Cmd_DualBoard_Sync(void);

void Robot_Cmd_Init(void)
{
    // topic 槽位表在 Robot_Config.c 静态装配，无需运行时注册
}

void Robot_Cmd_Update(void)
{

    System_State_Report_Remote(DBUS.offline.is_online);//向系统状态模块传入遥控器在线状态

    if (sys_state.error.bit.remote_lost)
    {
        Cmd_Handle_Safe_Mode();
    }
    else if (DBUS.Ctrl_Mode == 1) {
        Cmd_Update_Mouse_Key();
    }
    else {
        Cmd_Update_Remote_Ctrl();
    }

    if (!vision_Recv.offline.is_online) {
        System_State_Report(ID_VISION,STATUS_LOST);
    }
    else {
        System_State_Report(ID_VISION,STATUS_RUN);
    }

    // 双板通信
    Cmd_DualBoard_Sync();
}

/**
 * @brief 安全模式清除物理输出
 */
static void Cmd_Handle_Safe_Mode(void)
{
    chassis_cmd.mode = CHASSIS_CMD_SAFE;
    gimbal_cmd.mode  = GIMBAL_CMD_SAFE;
    shoot_cmd.mode   = SHOOT_CMD_SAFE;

    chassis_cmd.target_vx = 0.0f;
    chassis_cmd.target_vy = 0.0f;
    chassis_cmd.target_vw = 0.0f;

    vision_fire_pending = false;
    shoot_cmd.feed_enable = false;
    shoot_cmd.trigger_single = false;
    shoot_cmd.trigger_auto   = false;
    shoot_cmd.bullet_speed = 0.0f;
}

/**
 * @brief 遥控器模式
 */
static void Cmd_Update_Remote_Ctrl(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint8_t s1 = DBUS.Remote.S1;
    const uint8_t s2 = DBUS.Remote.S2;
    const bool trigger_single = vision_fire_pending && s1 == 2 && s2 == 2;
    Vision_Recv_t vision = vision_Recv;

    if (trigger_single)
    {
        //云台目标和单发请求使用同一帧视觉数据
        vision = vision_fire_frame;
        vision.offline.is_online = HAL_GetTick() - vision.offline.last_feed_tick < VISION_OFFLINE_TIME;
    }
    vision_fire_pending = false;

    __set_PRIMASK(primask);

    const bool vision_tracking = (s2 == 2 || s2 == 3) &&
                                 vision.offline.is_online && vision.target_found;

    //底盘
    chassis_cmd.target_vx = (float)DBUS.Remote.CH1 * RC_ROCKER_XY_COEF;
    chassis_cmd.target_vy = -(float)DBUS.Remote.CH0 * RC_ROCKER_XY_COEF;
    float active_vw       = -(float)DBUS.Remote.Dial * RC_ROCKER_VW_COEF;
    // 云台首次允许闭环时，用当前姿态初始化目标。
    static bool startup_target_set = false;
    if (!startup_target_set) {
        const Global_Mode_e mode = sys_state.global_mode;
        const bool can_start = imu_ctrl_flag.fusion_enabled &&
                               sys_state.task_health.IMU == STATUS_RUN &&
                               mode != GLOBAL_INIT_STAGE &&
                               mode != GLOBAL_STANDBY &&
                               mode != GLOBAL_SAFE_LOCK;

        if (can_start) {
            gimbal_cmd.target_yaw = IMU_Data.yaw;
            gimbal_cmd.target_pitch = MATH_Limit_float(IMU_Data.pitch, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG);
            gimbal_cmd.target_yaw_rate = 0.0f;
            gimbal_cmd.target_pitch_rate = 0.0f;
            gimbal_cmd.mode = GIMBAL_CMD_MANUAL;
            startup_target_set = true;
        }
    }if (startup_target_set && vision_tracking) {
        gimbal_cmd.mode = GIMBAL_CMD_AUTO_AIM;
        // Vision_Decode 已将 yaw_plan 转为 rad/s。
        gimbal_cmd.target_yaw_rate = MATH_Limit_float(
            vision.yaw_plan * vision_yaw_ff_gain,
            -VISION_YAW_FF_MAX, VISION_YAW_FF_MAX);
        gimbal_cmd.target_yaw = -vision.yaw;
        gimbal_cmd.target_yaw = normalize_to_pi(gimbal_cmd.target_yaw * DEG2RAD) * RAD2DEG;

        gimbal_cmd.target_pitch_rate = -vision.pitch_plan * DEG2RAD;
        gimbal_cmd.target_pitch = vision.pitch;
        gimbal_cmd.target_pitch = MATH_Limit_float(gimbal_cmd.target_pitch, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG);
    } else if (startup_target_set) {
        // 退出自瞄时，从当前姿态接回摇杆控制。
        if (gimbal_cmd.mode == GIMBAL_CMD_AUTO_AIM) {
            gimbal_cmd.target_yaw = IMU_Data.yaw;
            gimbal_cmd.target_pitch = MATH_Limit_float(IMU_Data.pitch, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG);
        }
        gimbal_cmd.mode = GIMBAL_CMD_MANUAL;
        gimbal_cmd.target_yaw_rate = -(float)DBUS.Remote.CH2 * RC_YAW_COEF;
        gimbal_cmd.target_yaw += gimbal_cmd.target_yaw_rate;
        gimbal_cmd.target_yaw = normalize_to_pi(gimbal_cmd.target_yaw * DEG2RAD) * RAD2DEG;

        gimbal_cmd.target_pitch_rate = -(float)DBUS.Remote.CH3 * RC_PITCH_COEF;
        gimbal_cmd.target_pitch -= gimbal_cmd.target_pitch_rate;
        gimbal_cmd.target_pitch = MATH_Limit_float(gimbal_cmd.target_pitch, GIMBAL_PITCH_MIN_DEG, GIMBAL_PITCH_MAX_DEG);
    }
    // S1 上档停机，中档预转，下档允许拨弹。S2 下档由视觉给出开火许可。
    Shoot_Mode_e shoot_mode = SHOOT_CMD_READY;
    if ((s1 == 2 || s1 == 3) && (s2 == 1 || s2 == 2 || s2 == 3)) {
        const bool fire_allowed = s2 != 2 ||
                                  (gimbal_cmd.mode == GIMBAL_CMD_AUTO_AIM &&
                                   vision.fire_command);
        shoot_mode = (s1 == 2 && fire_allowed) ? SHOOT_CMD_FIRE : SHOOT_CMD_RUN;
    }
    shoot_cmd.feed_enable = (s1 == 2);
    shoot_cmd.trigger_auto = (shoot_mode == SHOOT_CMD_FIRE);

    if (trigger_single && shoot_mode == SHOOT_CMD_FIRE)
    {
        shoot_cmd.trigger_single = true;
    }

    shoot_cmd.mode = shoot_mode;
    chassis_cmd.mode = CHASSIS_CMD_FREE;
    chassis_cmd.target_vw = active_vw;
}
/**
 * @brief 键鼠模式
 */
static void Cmd_Update_Mouse_Key(void)
{
    shoot_cmd.mode = SHOOT_CMD_READY;
    vision_fire_pending = false;
    shoot_cmd.trigger_single = false;
    shoot_cmd.trigger_auto = false;
    shoot_cmd.feed_enable = false;
}
/**
 * @brief 双板数据同步逻辑
 */
static void Cmd_DualBoard_Sync(void)
{
    // 放大并四舍五入取整
    int32_t int_vx = (int32_t)roundf(chassis_cmd.target_vx * 100.0f);
    int32_t int_vy = (int32_t)roundf(chassis_cmd.target_vy * 100.0f);
    int32_t int_vr = (int32_t)roundf(chassis_cmd.target_vw * 100.0f);
    // 当前安装方向下，对外上报的云台 Pitch 取 IMU 的 Roll。
    int32_t int_pitch = (int32_t)roundf(IMU_Data.roll);

    int_vx = MATH_Limit_int16(int_vx, -1024, 1023);
    int_vy = MATH_Limit_int16(int_vy, -1024, 1023);
    int_vr = MATH_Limit_int16(int_vr, -1024, 1023);
    int_pitch = MATH_Limit_int16(int_pitch, -16, 15);

    g2c.vx    = (int16_t)int_vx;
    g2c.vy    = (int16_t)int_vy;
    g2c.vr    = (int16_t)int_vr;
    g2c.pitch = (int8_t)int_pitch;

    g2c.key_q         = DBUS.KeyBoard.Q;
    g2c.key_e         = DBUS.KeyBoard.E;
    g2c.key_v         = DBUS.KeyBoard.V;
    g2c.key_shift     = DBUS.KeyBoard.Shift;
    g2c.key_ctrl      = DBUS.KeyBoard.Ctrl;

    g2c.romoteOnLine  = DBUS.offline.is_online;
    g2c.S1            = DBUS.Remote.S1;
    g2c.S2            = DBUS.Remote.S2;

    g2c.fire_wheel    = Is_Group_Online(SHOOT);
    g2c.gimbal_lixian = Is_Group_Online(GIMBAL);

    uint8_t buf[8];
    G2C_pack(&g2c, buf);
    CAN_Send_Msg(&hfdcan1, 0x231, buf, 8);


#if USART10_VISION_ENABLED
    if (huart10.gState == HAL_UART_STATE_READY) {
        vision_Send.pitch = IMU_Data.pitch;
        vision_Send.yaw = -IMU_Data.yaw;
        vision_Send.pitch_omega = IMU_Data.gyro[1] * RAD2DEG;
        vision_Send.yaw_omega = -IMU_Data.gyro[2] * RAD2DEG;
        vision_Send.mode = 0;
        vision_Send.bullet_speed = Referee.shoot_data.initial_speed * 100.0f; // 实测弹速乘以 10，单位 0.1 m/s

        Vision_Encode(&vision_Send, vision_buf);
        HAL_UART_Transmit_DMA(&huart10, vision_buf, VISION_SEND_LEN);
    }
#endif
}

/**
 * @brief 双板通信接收回调 (解算 Protocol_Rx_t)
 * @note  必须挂载到 CAN Rx FIFO 中断的回调函数中
 * @param device_ptr CAN设备指针(hcan)
 * @param data 接收到的8字节数据指针
 */
void DualBoard_CAN_Rx_Callback(void *instance, uint8_t *data)
{
    if (instance == NULL || data == NULL) return;
    C2G_unpack(data, (C2G_t *)instance);
}

void Vision_UART_Rx_Callback(uint8_t *Data, void *device_ptr, uint16_t size)
{
    if (Data == NULL || device_ptr == NULL || size != VISION_RECV_LEN) return;

    Vision_Recv_t frame = {0};
    if (!Vision_Decode(Data, &frame) ||
        !isfinite(frame.yaw) || !isfinite(frame.pitch) ||
        !isfinite(frame.yaw_plan) || !isfinite(frame.pitch_plan)) {
        return;
    }

    Vision_Recv_t *recv = device_ptr;

    const bool fire_now = frame.target_found && frame.fire_command;
    const bool fire_last = recv->target_found && recv->fire_command;

    //保存有效开火许可的上升沿及其对应视觉帧
    if (fire_now && !fire_last &&
        DBUS.Ctrl_Mode == 0 &&
        DBUS.Remote.S1 == 2 && DBUS.Remote.S2 == 2)
    {
        vision_fire_frame = frame;
        vision_fire_pending = true;
    }

    //在线状态由 Offline_Monitor 更新
    frame.offline.is_online = recv->offline.is_online;
    *recv = frame;
}
