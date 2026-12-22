//
// Created by user on 2026/10/16.
//

#include "Shoot_Ctrl.h"
#include "System_State.h"
#include "Robot_Config.h"
#include "Robot_Cmd.h"
#include "Horizon_MATH.h"
#include "VT13.h"
#include "DBUS.h"
#include "Referee.h"
#include "Vofa.h"

// 弹槽对齐基准，单位为电机编码器计数，填入实测对齐位置。
#define FEED_ZERO_OFFSET_COUNTS 682.665f
#define FEED_FINISH_ERROR_COUNTS 30.0f //拨弹到位误差，编码器计数

static Shoot_Ctrl_Block_t shoot_ctrl;

const Shoot_Ctrl_Block_t *Shoot_Control_Get_State(void)
{
    return &shoot_ctrl;
}

static int16_t Shoot_Calc_Friction_Current(const PID_t *speed_pid)
{
    return (int16_t)MATH_Limit_float(speed_pid->Output, -speed_pid->MaxOut, speed_pid->MaxOut);
}

static void Shoot_Send_Friction_Current(int16_t left, int16_t right, int16_t upper)
{
    shoot_ctrl.First_Lfire_current_cmd = left;
    shoot_ctrl.First_Rfire_current_cmd = right;
    shoot_ctrl.First_Ufire_current_cmd = upper;
    DJI_Motor_Send(&hfdcan1, 0x200, left, right, upper, 0);
}

/**
 * @brief 发射机构控制初始化
 * @param MOTOR 发射机构电机总结构体指针
 * @return uint8_t 初始化状态
 */
uint8_t Shoot_Control_Init(void)
{
    shoot_ctrl.motor_ratio = 1.0f;//拨盘电机减速比
    shoot_ctrl.feed_ratio = 1.0f;//拨盘齿轮减速比
    shoot_ctrl.slot_num = 6.0f;//拨盘一圈弹槽数量
    shoot_ctrl.use_smoothing = 0;//不开启平滑连发
    shoot_ctrl.dir_sign = 1;//拨盘旋向为反
    shoot_ctrl.Feeder_Count.target_freq = 0.3;//目标弹频

    shoot_ctrl.First_Lfire_speed  = -5100.0f; //一级左摩擦轮目标转速
    shoot_ctrl.First_Rfire_speed  = -5100.0f;  //一级右摩擦轮目标转速
    shoot_ctrl.First_Ufire_speed  = -5100.0f;  //一级上摩擦轮目标转速
    // shoot_ctrl.Second_Lfire_speed = -5800.0f; //二级左摩擦轮目标转速
    // shoot_ctrl.Second_Rfire_speed = 5800.0f;  //二级右摩擦轮目标转速
    // shoot_ctrl.Second_Ufire_speed = 5800.0f;  //二级上摩擦轮目标转速

    shoot_ctrl.Counts_Shoot=shoot_ctrl.motor_ratio * shoot_ctrl.feed_ratio * 8192.0f / shoot_ctrl.slot_num;//计算拨盘每一发需要的编码器值
    // 拨盘电机PID参数初始化
    float PID_Bmotor_P[3] = {0.525f,   0.0f,  0.0f};
    PID_Init(&shoot_ctrl.Bmotor_P, 80.0f, 30.0f, PID_Bmotor_P,
        0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float PID_Bmotor_S[3] = {-0.485f,   0.0f,   0.0f};
    PID_Init(&shoot_ctrl.Bmotor_S, 30.0f, 10.0f, PID_Bmotor_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    //六个摩擦轮 PID参数初始化
    float PID_First_Lfire_S[3] = {6.5f,   0.0f,  0.0f};//6.75
    PID_Init(&shoot_ctrl.First_Lfire_S, 20000.0f, 1000.0f, PID_First_Lfire_S,
        0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);

    float PID_First_Rfire_S[3] = {6.5f,   0.0f,  0.0f};//6.75
    PID_Init(&shoot_ctrl.First_Rfire_S, 20000.0f, 1000.0f, PID_First_Rfire_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);

    float PID_First_Ufire_S[3] = {6.5f,   0.0f,  0.0f};//6.75
    PID_Init(&shoot_ctrl.First_Ufire_S, 20000.0f, 1000.0f, PID_First_Ufire_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);

    // float PID_Second_Lfire_S[3] = {10.0f,   0.0f,   0.0f};
    // PID_Init(&shoot_ctrl.Second_Lfire_S, 16000.0f, 1000.0f, PID_Second_Lfire_S,
    //          0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    //
    // float PID_Second_Rfire_S[3] = {10.0f,   0.0f,   0.0f};
    // PID_Init(&shoot_ctrl.Second_Rfire_S, 16000.0f, 1000.0f, PID_Second_Rfire_S,
    //          0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    //
    // float PID_Second_Ufire_S[3] = {10.0f,   0.0f,   0.0f};
    // PID_Init(&shoot_ctrl.Second_Ufire_S, 16000.0f, 1000.0f, PID_Second_Ufire_S,
    //          0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    //向系统下发发射当前状态，准备中
    System_State_Report(ID_SHOOT, STATUS_PREPARING);
    return 1;
}

/**
 * @brief 卡弹检测TODO
 */
void Automatic_Shoot_Control(const Shoot_Motor_Group_t *g_motor)
{

}

/**
 * @brief 发送摩擦轮电流并返回本周期拨盘电流
 */
float Shoot_Control_Task(const Shoot_Motor_Group_t *g_motor, float dt) {
    static uint32_t last_shot_time = 0;
    static bool is_init = false;
    static bool is_feeding = false;   //正在执行当前一格
    static bool shot_pending = false; //等待执行的单发请求
    static float smooth_ref = 0.0f;
    static float feed_target = 0.0f;

    // 空指针保护
    if (g_motor == NULL ) {
        System_State_Report(ID_SHOOT, STATUS_ERROR);
        Shoot_Send_Friction_Current(0, 0, 0);
        return 0.0f;
    }
    // 状态汇报
    if (!Is_Group_Online(SHOOT)) {
        System_State_Report(ID_SHOOT, STATUS_LOST);
    }
    else{System_State_Report(ID_SHOOT, STATUS_RUN);}
    // 判断系统状态
    bool is_system_locked = (sys_state.global_mode == GLOBAL_SAFE_LOCK ||
                             sys_state.global_mode == GLOBAL_STANDBY ||
                             sys_state.global_mode == GLOBAL_INIT_STAGE);
    //保存进入这里之前的中断屏蔽状态
    const uint32_t primask = __get_PRIMASK();
    //暂时屏蔽可屏蔽中断
    __disable_irq();

    const Shoot_Mode_e mode = shoot_cmd.mode;
    const bool feed_enable = shoot_cmd.feed_enable;
    const bool trigger_auto = shoot_cmd.trigger_auto;
    const bool trigger_single = shoot_cmd.trigger_single;
    //当前请求已经读取，清除共享的单发请求标志
    shoot_cmd.trigger_single = false;
    //恢复进入前的中断屏蔽状态
    __set_PRIMASK(primask);
    if (mode == SHOOT_CMD_SAFE || is_system_locked)
    {
        // 清空PID
        PID_Clear(&shoot_ctrl.Bmotor_P);
        PID_Clear(&shoot_ctrl.Bmotor_S);
        shoot_ctrl.First_Lfire_speed = 0.0f;
        shoot_ctrl.First_Rfire_speed = 0.0f;
        shoot_ctrl.First_Ufire_speed = 0.0f;
        // shoot_ctrl.Second_Lfire_speed = 0.0f;
        // shoot_ctrl.Second_Rfire_speed = 0.0f;
        // shoot_ctrl.Second_Ufire_speed = 0.0f;
        shoot_ctrl.Bmotor_P.Ref = g_motor->DM4310_Feed.Angle_Infinite;
        smooth_ref = g_motor->DM4310_Feed.Angle_Infinite;
        is_init = false;
        is_feeding = false;
        shot_pending = false;
        Shoot_Send_Friction_Current(0, 0, 0);
        return 0.0f;
    }
    // 发弹检测
    bool bullet_fired = Update_Shoot_Det_Dynamic(
        g_motor->DJI_3508_First_Shoot_L.Speed_now,
        g_motor->DJI_3508_First_Shoot_R.Speed_now,
               dt, &shoot_ctrl.Det_Count);

    // 根据剩余热量计算动态弹频
    //shoot_ctrl.Feeder_Count.target_freq = Heat_Freq_Ctrl(0.4f,shoot_cmd.heat_max,shoot_cmd.heat_now,shoot_cmd.cool,bullet_fired,dt,18,10);

    //包含摩擦轮是否开启
    if (mode == SHOOT_CMD_READY)
    {
        shoot_ctrl.First_Lfire_speed = 0.0f;
        shoot_ctrl.First_Rfire_speed = 0.0f;
        shoot_ctrl.First_Ufire_speed = 0.0f;
        // shoot_ctrl.Second_Lfire_speed = 0.0f;
        // shoot_ctrl.Second_Rfire_speed = 0.0f;
        // shoot_ctrl.Second_Ufire_speed = 0.0f;
        shoot_ctrl.Bmotor_P.Ref = smooth_ref = g_motor->DM4310_Feed.Angle_Infinite;
        shoot_ctrl.Feeder_Count.target_pos_cnt = shoot_ctrl.dir_sign *
            (int32_t)ceilf((smooth_ref - FEED_ZERO_OFFSET_COUNTS) /
                          shoot_ctrl.Counts_Shoot - 0.1f);

        // READY 清除拨盘 PID 历史并将发射机构电流清零。
        PID_Clear(&shoot_ctrl.Bmotor_P);
        PID_Clear(&shoot_ctrl.Bmotor_S);
        is_init = false;
        is_feeding = false;
        shot_pending = false;
        Shoot_Send_Friction_Current(0, 0, 0);
        return 0.0f;
    }
    if (mode == SHOOT_CMD_RUN || mode == SHOOT_CMD_FIRE) {
        shoot_ctrl.First_Lfire_speed  = -5250.0f; //一级左摩擦轮目标转速
        shoot_ctrl.First_Rfire_speed  = -5250.0f;  //一级右摩擦轮目标转速
        shoot_ctrl.First_Ufire_speed  = -5250.0f;  //一级上摩擦轮目标转速 //5400 15.4  5000 14.9  4800 14.3
        // shoot_ctrl.Second_Lfire_speed = 5800.0f; //二级左摩擦轮目标转速
        // shoot_ctrl.Second_Rfire_speed = 5800.0f;  //二级右摩擦轮目标转速
        // shoot_ctrl.Second_Ufire_speed = 5800.0f;  //二级上摩擦轮目标转速
    }

    float feed_current = 0.0f;

if (!feed_enable)
{
    PID_Clear(&shoot_ctrl.Bmotor_P);
    PID_Clear(&shoot_ctrl.Bmotor_S);
    is_init = false;
    is_feeding = false;
    shot_pending = false;
}
else
{
    //空闲时记录单发请求
    if (trigger_single && !is_feeding)
    {
        shot_pending = true;
    }

    uint32_t now = HAL_GetTick();
    uint32_t interval = (uint32_t)(1000.0f /
                                  shoot_ctrl.Feeder_Count.target_freq);

    //首发立即启动，后续满足间隔且当前一格完成后再启动
    if (!is_feeding && (shot_pending || trigger_auto) &&
        (!is_init || now - last_shot_time >= interval))
    {
        if (!is_init)
        {
            smooth_ref = g_motor->DM4310_Feed.Angle_Infinite;

            //按旋转方向选择前方最近的槽位
            shoot_ctrl.Feeder_Count.target_pos_cnt = (int32_t)floorf(
                (smooth_ref - FEED_ZERO_OFFSET_COUNTS) *
                (float)shoot_ctrl.dir_sign / shoot_ctrl.Counts_Shoot) + 1;

            float first_target = FEED_ZERO_OFFSET_COUNTS +
                (float)shoot_ctrl.Feeder_Count.target_pos_cnt *
                shoot_ctrl.Counts_Shoot * (float)shoot_ctrl.dir_sign;

            //已在该槽位的到位范围内，本次继续进一格
            if (fabsf(first_target - smooth_ref) < FEED_FINISH_ERROR_COUNTS)
            {
                shoot_ctrl.Feeder_Count.target_pos_cnt++;
            }

            is_init = true;
        }
        else
        {
            //后续发弹直接进一格
            shoot_ctrl.Feeder_Count.target_pos_cnt++;
        }

        //每次目标都由固定零点和弹槽索引计算
        feed_target = FEED_ZERO_OFFSET_COUNTS +
            (float)shoot_ctrl.Feeder_Count.target_pos_cnt *
            shoot_ctrl.Counts_Shoot * (float)shoot_ctrl.dir_sign;

        is_feeding = true;
        shot_pending = false;
        last_shot_time = now;
    }

    //视觉归零后继续跟踪已确定的目标
    if (is_init)
    {
        if (shoot_ctrl.use_smoothing)
        {
            float step = shoot_ctrl.Feeder_Count.target_freq *
                         shoot_ctrl.Counts_Shoot * dt;

            if (smooth_ref > feed_target)
            {
                smooth_ref -= step;
                if (smooth_ref < feed_target)
                    smooth_ref = feed_target;
            }
            else if (smooth_ref < feed_target)
            {
                smooth_ref += step;
                if (smooth_ref > feed_target)
                    smooth_ref = feed_target;
            }
        }
        else
        {
            smooth_ref = feed_target;
        }

        shoot_ctrl.Bmotor_P.Ref = smooth_ref;
        PID_Calculate(&shoot_ctrl.Bmotor_P,
                      g_motor->DM4310_Feed.Angle_Infinite,
                      shoot_ctrl.Bmotor_P.Ref);
        PID_Calculate(&shoot_ctrl.Bmotor_S,
                      g_motor->DM4310_Feed.Speed_now,
                      shoot_ctrl.Bmotor_P.Output);
        feed_current = shoot_ctrl.Bmotor_S.Output;

        //到位后完成当前一格
        if (is_feeding &&
            fabsf(feed_target - g_motor->DM4310_Feed.Angle_Infinite)
                < FEED_FINISH_ERROR_COUNTS)
        {
            is_feeding = false;
        }
    }
}
    shoot_ctrl.First_Lfire_S.Ref=shoot_ctrl.First_Lfire_speed;
    shoot_ctrl.First_Rfire_S.Ref=shoot_ctrl.First_Rfire_speed;
    shoot_ctrl.First_Ufire_S.Ref=shoot_ctrl.First_Ufire_speed;
    // shoot_ctrl.Second_Lfire_S.Ref=shoot_ctrl.Second_Lfire_speed;
    // shoot_ctrl.Second_Rfire_S.Ref=shoot_ctrl.Second_Rfire_speed;
    // shoot_ctrl.Second_Ufire_S.Ref=shoot_ctrl.Second_Ufire_speed;

    PID_Calculate(&shoot_ctrl.First_Lfire_S, g_motor->DJI_3508_First_Shoot_L.Speed_now, shoot_ctrl.First_Lfire_S.Ref);
    PID_Calculate(&shoot_ctrl.First_Rfire_S, g_motor->DJI_3508_First_Shoot_R.Speed_now, shoot_ctrl.First_Rfire_S.Ref);
    PID_Calculate(&shoot_ctrl.First_Ufire_S, g_motor->DJI_3508_First_Shoot_U.Speed_now, shoot_ctrl.First_Ufire_S.Ref);
    // PID_Calculate(&shoot_ctrl.Second_Lfire_S, g_motor->DJI_3508_Second_Shoot_L.Speed_now, shoot_ctrl.Second_Lfire_S.Ref);
    // PID_Calculate(&shoot_ctrl.Second_Rfire_S, g_motor->DJI_3508_Second_Shoot_R.Speed_now, shoot_ctrl.Second_Rfire_S.Ref);
    // PID_Calculate(&shoot_ctrl.Second_Ufire_S, g_motor->DJI_3508_Second_Shoot_U.Speed_now, shoot_ctrl.Second_Ufire_S.Ref);

    Shoot_Send_Friction_Current(
        Shoot_Calc_Friction_Current(&shoot_ctrl.First_Lfire_S),
        Shoot_Calc_Friction_Current(&shoot_ctrl.First_Rfire_S),
        Shoot_Calc_Friction_Current(&shoot_ctrl.First_Ufire_S));
    //DJI_Motor_Send(&hfdcan1,0x1FF,shoot_ctrl.Second_Lfire_S.Output,shoot_ctrl.Second_Rfire_S.Output,shoot_ctrl.Second_Ufire_S.Output,0);
    return feed_current;
}
/**
 * @brief  动态 dt 射击检测函数
 * @param  speed1: 摩擦轮1转速
 * @param  speed2: 摩擦轮2转速
 * @param  dt: 当前帧与上一帧的真实时间差（s）
 * @param  det: 检测器结构体指针
 * @retval bool: 是否成功检测到一发子弹射出
 */
bool Update_Shoot_Det_Dynamic(float speed1, float speed2, float dt, ShootDet_t *det) {
    // 防止 dt <= 0 导致除以零或逻辑错误
    if (dt <= 0.0001f) dt = BASE_DT;
    det->last_cnt = det->cnt;
    float val = (fabsf(speed1) + fabsf(speed2)) / 2.0f;
    // 初始化
    if (!det->init) {
        det->base = val;
        det->last_val = val;
        det->max_drop_in_round = 0;
        det->cool_down_timer = 0.0f;
        det->t_out_timer = 0.0f;
        det->init = true;
        return false;
    }
    // 斜率计算 (每秒跌落的 RPM)
    float slope_per_sec = (det->last_val - val) / dt;
    det->last_val = val;
    // 根据dt动态调整低通滤波系数
    float alpha_up = (K_UP_BASE * dt) / (BASE_DT + (K_UP_BASE - 1.0f) * (BASE_DT - dt));
    float alpha_dn = (K_DN_BASE * dt) / (BASE_DT + (K_DN_BASE - 1.0f) * (BASE_DT - dt));
    // 限幅
    if (alpha_up > 1.0f) alpha_up = 1.0f; else if (alpha_up < 0.0f) alpha_up = 0.0f;
    if (alpha_dn > 1.0f) alpha_dn = 1.0f; else if (alpha_dn < 0.0f) alpha_dn = 0.0f;
    // 更新基准线
    if (val > det->base) {
        det->base = (alpha_up * val) + (1.0f - alpha_up) * det->base;
    } else {
        det->base = (alpha_dn * val) + (1.0f - alpha_dn) * det->base;
    }
    float drop = det->base - val;
    bool shoot_done = false;
    // 冷却定时器递减
    if (det->cool_down_timer > 0.0f) {
        det->cool_down_timer -= dt;
        det->armed = false;
        return false;
    }
    // 检测状态机
    if (!det->armed) {
        // 未触发状态：检测是否满足射击瞬间跌落条件
        if (drop > TH_FIRE && drop < TH_FIRE_MAX && slope_per_sec > MIN_SLOPE_PER_SEC && val > 4500.0f) {
            det->armed = true;
            det->max_drop_in_round = drop;
            det->t_out_timer = 0.0f; // 清空超时计时
        }
    } else {
        // 已触发状态：累加超时时间
        det->t_out_timer += dt;
        if (drop > det->max_drop_in_round) {
            det->max_drop_in_round = drop;
        }
        // 判定转速是否开始回升
        bool condition_relative = (drop < det->max_drop_in_round * (1.0f - RELATIVE_RECOVER));
        bool condition_absolute = (drop < TH_RST_SAFE);
        if (condition_relative || condition_absolute) {
            // 成功检测到射击完成
            det->armed = false;
            det->cnt++;
            det->cool_down_timer = COOLDOWN_DURATION; // 加载冷却时间
            det->max_drop_in_round = 0;
            shoot_done = true;
        }
        else if (det->t_out_timer >= TIMEOUT_DURATION) {
            // 超时未回升，强行复位
            det->armed = false;
            det->max_drop_in_round = 0;
        }
    }
    return shoot_done;
}

/**
 * @brief  枪口热量控制
 * @note   通过摩擦轮掉速检测与裁判系统数据融合计算实时热量，并引入安全余量动态调整最大容许发弹频率
 * @param  kp           发弹频率控制的比例系数
 * @param  heat_max     最大热量上限
 * @param  heat_now     当前裁判系统反馈热量
 * @param  cool         枪口冷却速度
 * @param  is_shot      是否检测到弹丸射出
 * @param  dt           当前帧与上一帧的运行时间差 (单位: 秒)
 * @param  max_freq     最大允许发弹频率 (单位: Hz)
 * @param  remain_heat  剩余热量
 * @return float        经过热量限制及幅值控制后的最终目标发弹频率 (单位: Hz)
 */
float Heat_Freq_Ctrl(float kp, float heat_max,float heat_now,float cool, bool is_shot, float dt, float max_freq, float remain_heat) {
    static float internal_heat = 0.0f;
    static float target_freq = 0.0f;
    // 累计热量计算
    if (is_shot) {
        internal_heat += 10.0f;
    }
    // 减去枪口冷却
    internal_heat -= cool * dt;
    // 与裁判系统数据融合校准
    if (internal_heat < heat_now) {
        internal_heat = heat_now;
    }
    // 根据剩余热量动态计算安全射频
    target_freq = kp * (heat_max - internal_heat - remain_heat);
    // 限制最大射频上限
    return MATH_Limit_float(target_freq, 0.0f, max_freq);
}
