#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 两轴云台与 J4310 升降脖子一体化控制模块（含 DM 使能状态机与缩头归中安全联锁）/ Integrated 2-axis gimbal and J4310 lifting neck controller with DM enable FSM and retract-centering interlock
depends:
- QDU-Robomaster/Motor@same-or-dev
- QDU-Robomaster/CMD@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "CMD.hpp"
#include "GimbalMbc.hpp"
#include "Motor.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "logger.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

/**
 * @brief 两轴云台与 J4310 升降脖子一体化控制模块
 *        Integrated 2-axis gimbal and J4310 lifting neck controller module
 * @note 1 ms 固定周期执行串级 PID / 模型前馈与 ESO（GimbalMbc）、DM 电机状态机及缩颈联锁
 *       （先放平 Pitch 并使 Yaw 回中，再允许缩颈）。
 *       Runs a 1 ms periodic cascade PID / model feedforward & ESO (GimbalMbc), DM motor
 *       state FSM, and retract interlock (level Pitch + center Yaw before retracting).
 */
class NeckGimbal
{
 public:
  /**
   * @brief NeckGimbal 配置参数（单车标定值由 BSP 的 xrobot.yaml 注入）
   *        Configuration parameters for NeckGimbal (per-robot calibrated values are
   *        supplied by the BSP's xrobot.yaml)
   */
  struct Param
  {
    LibXR::PID<float>::Param pid_yaw_angle;   ///< Yaw 角度外环 PID / Yaw outer angle PID
    LibXR::PID<float>::Param pid_yaw_omega;   ///< Yaw 角速度内环 PID / Yaw inner angular velocity PID
    LibXR::PID<float>::Param pid_pit_angle;   ///< Pitch 角度外环 PID / Pitch outer angle PID
    LibXR::PID<float>::Param pid_pit_omega;   ///< Pitch 角速度内环 PID / Pitch inner angular velocity PID
    LibXR::PID<float>::Param pid_neck_angle;  ///< Neck 位置外环 PID / Neck outer position PID
    LibXR::PID<float>::Param pid_neck_omega;  ///< Neck 速度内环 PID / Neck inner velocity PID

    float neck_mit_kp;  ///< 脖子 MIT 位置刚度（>0 时启用 MIT）/ Neck MIT position stiffness (enables MIT when >0)
    float neck_mit_kd;  ///< 脖子 MIT 速度阻尼 / Neck MIT velocity damping

    float yaw_zero;       ///< Yaw 机械零点 (rad) / Yaw mechanical zero angle (rad)
    float pit_zero;       ///< Pitch 机械零点 (rad) / Pitch mechanical zero angle (rad)
    float pit_max_angle;  ///< Pitch 仰角上限 (rad) / Pitch max elevation limit (rad)
    float pit_min_angle;  ///< Pitch 俯角下限 (rad) / Pitch min depression limit (rad)
    float level_pitch;    ///< 归中/缩头时的水平 Pitch (rad) / Leveled Pitch target during centering/shrink (rad)

    float neck_stretch_pos;    ///< 伸头位置目标 (rad) / Neck extended target position (rad)
    float neck_shrink_pos;     ///< 缩头位置目标 (rad) / Neck retracted target position (rad)
    float neck_angle_upper;    ///< 伸出到位判定上限 (rad) / Upper angle bound for neck_extended (rad)
    float neck_angle_lower;    ///< 伸出到位判定下限 (rad) / Lower angle bound for neck_extended (rad)
    float neck_pit_tolerance;  ///< Pitch 到位/允许容差 (rad) / Pitch tolerance for interlock window (rad)
    float yaw_center_upper;    ///< Yaw 归中窗口上限 (rad) / Upper Yaw bound for centering window (rad)
    float yaw_center_lower;    ///< Yaw 归中窗口下限 (rad) / Lower Yaw bound for centering window (rad)

    float yaw_center_rate;     ///< Yaw 归中斜坡速率 (rad/s) / Yaw centering ramp rate (rad/s)
    float neck_ramp_rate;      ///< 升降脖子斜坡速率 (rad/s) / Neck motion ramp rate (rad/s)
    float manual_yaw_rate;     ///< 手操 Yaw 最大速率 (rad/s) / Manual Yaw rate scale (rad/s)
    float manual_pit_rate;     ///< 手操 Pitch 最大速率 (rad/s) / Manual Pitch rate scale (rad/s)
    float ai_yaw_rate;         ///< 自瞄 Yaw 追踪限速 (rad/s) / AI Yaw tracking slew rate limit (rad/s)
    float ai_pit_rate;         ///< 自瞄 Pitch 追踪限速 (rad/s) / AI Pitch tracking slew rate limit (rad/s)
    float ai_yaw_safe_gate;    ///< 自瞄 Yaw 跳变安全门限 (rad) / AI Yaw innovation safety gate (rad)
    float ai_ff_omega_limit;   ///< 自瞄前馈角速度限幅 (rad/s) / AI feedforward angular velocity clamp (rad/s)
    float ai_ff_accel_limit;   ///< 自瞄前馈角加速度限幅 (rad/s^2) / AI feedforward angular acceleration clamp (rad/s^2)

    bool pit_imu_reverse;           ///< 是否反转 Pitch IMU 符号 / Reverse Pitch IMU feedback sign
    bool yaw_imu_reverse;           ///< 是否反转 Yaw IMU 符号 / Reverse Yaw IMU feedback sign
    uint32_t interlock_timeout_ms;  ///< 伸/缩脖子联锁超时 (ms) / Neck extend/retract interlock timeout (ms)

    float pit_lc;          ///< Pitch 重力补偿幅值 (N·m) / Pitch gravity torque amplitude (N·m)
    float pit_theta;       ///< Pitch 重心偏置角 (rad) / Pitch CoM phase angle (rad)
    GimbalMbc::Param mbc;  ///< 云台模型补偿控制器参数 / Model-based gimbal controller parameters

    const char* gimbal_cmd_topic;    ///< 订阅云台控制指令 Topic / Subscribed gimbal command topic
    const char* gimbal_euler_topic;  ///< 订阅云台欧拉角 Topic / Subscribed gimbal Euler topic
    const char* gimbal_gyro_topic;   ///< 订阅云台陀螺仪 Topic / Subscribed gimbal gyro topic
    const char* yaw_angle_topic;     ///< 发布 Yaw 相对零点角度 Topic / Published Yaw relative angle topic
    const char* pit_angle_topic;     ///< 发布 Pitch 相对零点角度 Topic / Published Pitch relative angle topic
    const char* neck_ext_topic;      ///< 发布脖子伸出就绪标志 Topic / Published neck-extended state topic

    LibXR::Thread::Priority thread_priority;  ///< 控制线程优先级 / Control thread priority
  };

  /// 云台与升降脖子工作模式 / Gimbal and lifting neck operating modes
  enum class Mode : uint8_t
  {
    RELAX =
        0,  ///< 全部失能放松（左拨杆急停锁存）/ Relax all motors (left-switch kill latch)
    NORMAL = 1,  ///< 正常手操或自瞄（须脖子伸出到位）/ Normal manual or AI control
                 ///< (requires neck extended)
    STRETCH =
        2,  ///< 伸头并回水平/归中 / Extend neck while leveling Pitch and centering Yaw
    SHRINK = 3,  ///< 缩头（须 Pitch 放平且 Yaw 入窗）/ Retract neck (requires Pitch
                 ///< leveled and Yaw centered)
    ENABLE = 4,  ///< 解除急停锁存并恢复右拨杆模式 / Clear kill latch and restore desired
                 ///< right-switch mode
  };

  /**
   * @brief 构造 NeckGimbal，注册事件回调并创建 1 ms 控制线程
   *        Construct NeckGimbal, bind mode/CMD events, and spawn the 1 ms control thread
   * @param motor_yaw Yaw 轴电机引用 / Yaw motor reference
   * @param motor_pit Pitch 轴电机引用 / Pitch motor reference
   * @param motor_neck 升降脖子电机引用 / Lifting neck motor reference
   * @param cmd 指令仲裁模块引用 / CMD arbitration module reference
   * @param task_stack_depth 控制线程栈深度 (bytes) / Control thread stack depth (bytes)
   * @param param 控制器参数配置 / Controller parameter configuration
   */
  NeckGimbal(
      Motor& motor_yaw, Motor& motor_pit, Motor& motor_neck, CMD& cmd,
      uint32_t task_stack_depth = 2048U,
      const Param& param = {.pid_yaw_angle = {.k = 0.0f,
                                              .p = 0.0f,
                                              .i = 0.0f,
                                              .d = 0.0f,
                                              .i_limit = 0.0f,
                                              .out_limit = 0.0f,
                                              .cycle = true},
                            .pid_yaw_omega = {.k = 0.0f,
                                              .p = 0.0f,
                                              .i = 0.0f,
                                              .d = 0.0f,
                                              .i_limit = 0.0f,
                                              .out_limit = 0.0f,
                                              .cycle = false},
                            .pid_pit_angle = {.k = 0.0f,
                                              .p = 0.0f,
                                              .i = 0.0f,
                                              .d = 0.0f,
                                              .i_limit = 0.0f,
                                              .out_limit = 0.0f,
                                              .cycle = false},
                            .pid_pit_omega = {.k = 0.0f,
                                              .p = 0.0f,
                                              .i = 0.0f,
                                              .d = 0.0f,
                                              .i_limit = 0.0f,
                                              .out_limit = 0.0f,
                                              .cycle = false},
                            .pid_neck_angle = {.k = 0.0f,
                                               .p = 0.0f,
                                               .i = 0.0f,
                                               .d = 0.0f,
                                               .i_limit = 0.0f,
                                               .out_limit = 0.0f,
                                               .cycle = false},
                            .pid_neck_omega = {.k = 0.0f,
                                               .p = 0.0f,
                                               .i = 0.0f,
                                               .d = 0.0f,
                                               .i_limit = 0.0f,
                                               .out_limit = 0.0f,
                                               .cycle = false},
                            .neck_mit_kp = 0.0f,
                            .neck_mit_kd = 0.0f,
                            .yaw_zero = 0.0f,
                            .pit_zero = 0.0f,
                            .pit_max_angle = 0.0f,
                            .pit_min_angle = 0.0f,
                            .level_pitch = 0.0f,
                            .neck_stretch_pos = 0.0f,
                            .neck_shrink_pos = 0.0f,
                            .neck_angle_upper = 0.0f,
                            .neck_angle_lower = 0.0f,
                            .neck_pit_tolerance = 0.03f,
                            .yaw_center_upper = 0.0f,
                            .yaw_center_lower = 0.0f,
                            .yaw_center_rate = 3.0f,
                            .neck_ramp_rate = 3.0f,
                            .manual_yaw_rate = 3.0f,
                            .manual_pit_rate = 1.5f,
                            .ai_yaw_rate = 8.0f,
                            .ai_pit_rate = 2.5f,
                            .ai_yaw_safe_gate = 1.5708f,
                            .ai_ff_omega_limit = 8.0f,
                            .ai_ff_accel_limit = 80.0f,
                            .pit_imu_reverse = false,
                            .yaw_imu_reverse = false,
                            .interlock_timeout_ms = 5000U,
                            .pit_lc = 0.0f,
                            .pit_theta = 0.0f,
                            .mbc = {.enable_pit = false,
                                    .enable_yaw = false,
                                    .j_pit = 0.0f,
                                    .j_yaw0 = 0.0f,
                                    .j_yaw_c2 = 0.0f,
                                    .j_yaw_s2 = 0.0f,
                                    .pit_kp = 0.0f,
                                    .pit_kd = 0.0f,
                                    .pit_wo = 0.0f,
                                    .pit_wmax = 0.0f,
                                    .yaw_kp = 0.0f,
                                    .yaw_kd = 0.0f,
                                    .yaw_wo = 0.0f,
                                    .yaw_wmax = 0.0f,
                                    .pit_b = 0.0f,
                                    .pit_tc = 0.0f,
                                    .yaw_b = 0.0f,
                                    .yaw_tc = 0.0f,
                                    .fric_eps = 0.0f,
                                    .pit_torque_max = 0.0f,
                                    .yaw_torque_max = 0.0f,
                                    .pit_yaw_acc = 0.0f,
                                    .base_tau = 0.0f,
                                    .coupling = false},
                            .gimbal_cmd_topic = "gimbal_cmd",
                            .gimbal_euler_topic = "gimbal_euler",
                            .gimbal_gyro_topic = "gimbal_gyro",
                            .yaw_angle_topic = "yawmotor_angle",
                            .pit_angle_topic = "pitchmotor_angle",
                            .neck_ext_topic = "neck_extended",
                            .thread_priority = LibXR::Thread::Priority::HIGH})
      : motor_yaw_(motor_yaw),
        motor_pit_(motor_pit),
        motor_neck_(motor_neck),
        cmd_(cmd),
        param_(param),
        pid_yaw_angle_(param.pid_yaw_angle),
        pid_yaw_omega_(param.pid_yaw_omega),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        pid_neck_angle_(param.pid_neck_angle),
        pid_neck_omega_(param.pid_neck_omega),
        topic_yaw_angle_(LibXR::Topic::CreateTopic<float>(param.yaw_angle_topic)),
        topic_pit_angle_(LibXR::Topic::CreateTopic<float>(param.pit_angle_topic)),
        topic_neck_ext_(LibXR::Topic::CreateTopic<bool>(param.neck_ext_topic)),
        mbc_(param.mbc),
        mbc_pit_(param.mbc.enable_pit && GimbalMbc::Valid(param.mbc)),
        mbc_yaw_(param.mbc.enable_yaw && GimbalMbc::Valid(param.mbc))
  {
    if ((param.mbc.enable_pit || param.mbc.enable_yaw) && !GimbalMbc::Valid(param.mbc))
    {
      XR_LOG_WARN("NeckGimbal: invalid mbc parameters, using PID");
    }

    auto lost_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, NeckGimbal* self, uint32_t event_id)
        {
          UNUSED(in_isr);
          UNUSED(event_id);
          self->SetMode(Mode::RELAX);
        },
        this);

    auto mode_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, NeckGimbal* self, uint32_t event_id)
        {
          UNUSED(in_isr);
          self->SetMode(static_cast<Mode>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_cb);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, lost_cb);

    gimbal_event_.Register(static_cast<uint32_t>(Mode::RELAX), mode_cb);
    gimbal_event_.Register(static_cast<uint32_t>(Mode::NORMAL), mode_cb);
    gimbal_event_.Register(static_cast<uint32_t>(Mode::STRETCH), mode_cb);
    gimbal_event_.Register(static_cast<uint32_t>(Mode::SHRINK), mode_cb);
    gimbal_event_.Register(static_cast<uint32_t>(Mode::ENABLE), mode_cb);

    thread_.Create(this, ThreadFunc, "NeckGimbal", task_stack_depth,
                   param_.thread_priority);
  }

  /// 获取模式事件端口（供 EventBinder 绑定）/ Get event port for EventBinder
  LibXR::Event& GetEvent() { return gimbal_event_; }

  /**
   * @brief 请求切换云台工作模式（RELAX 具最高优先级锁存）
   *        Request a gimbal mode change (RELAX acts as a kill latch until ENABLE)
   * @param mode 目标模式或 ENABLE/RELAX 控制事件 / Target mode or ENABLE/RELAX event
   */
  void SetMode(Mode mode)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (mode == Mode::RELAX)
    {
      kill_active_ = true;
      if (requested_mode_ != Mode::RELAX)
      {
        requested_mode_ = Mode::RELAX;
        mode_changed_ = true;
      }
      return;
    }

    if (mode == Mode::ENABLE)
    {
      kill_active_ = false;
      if (requested_mode_ != desired_active_mode_)
      {
        requested_mode_ = desired_active_mode_;
        mode_changed_ = true;
      }
      return;
    }

    desired_active_mode_ = mode;
    if (!kill_active_ && requested_mode_ != desired_active_mode_)
    {
      requested_mode_ = desired_active_mode_;
      mode_changed_ = true;
    }
  }

  /// 查询当前是否处于脖子伸出且云台可控状态 / Query whether the neck is currently
  /// extended
  bool IsNeckExtended() const { return neck_extended_; }

  /// 监控周期空钩子 / Periodic monitor hook
  void OnMonitor() {}

 private:
  static float WrapPi(float angle)
  {
    return std::remainderf(angle, static_cast<float>(LibXR::TWO_PI));
  }

  static void ThreadFunc(NeckGimbal* self) { self->RunLoop(); }

  void ResetAllPids()
  {
    pid_yaw_angle_.Reset();
    pid_yaw_omega_.Reset();
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    pid_neck_angle_.Reset();
    pid_neck_omega_.Reset();
  }

  void DriveDMMotorCmd(Motor& motor, const Motor::Feedback& fb,
                       const Motor::MotorCmd& cmd, LibXR::PID<float>& pid_ang,
                       LibXR::PID<float>& pid_vel)
  {
    if (fb.temp > 90.0f)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.Disable();
      return;
    }

    if (fb.state == 0U)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.Enable();
    }
    else if (fb.state != 1U)
    {
      pid_ang.Reset();
      pid_vel.Reset();
      motor.ClearError();
    }
    else
    {
      motor.Control(cmd);
    }
  }

  void DriveDMMotor(Motor& motor, const Motor::Feedback& fb, float torque_cmd,
                    LibXR::PID<float>& pid_ang, LibXR::PID<float>& pid_vel)
  {
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_TORQUE;
    cmd.torque = torque_cmd;
    DriveDMMotorCmd(motor, fb, cmd, pid_ang, pid_vel);
  }

  void DriveDMMotorMit(Motor& motor, const Motor::Feedback& fb, float pos_cmd,
                       float vel_cmd, float kp, float kd, float torque_ff)
  {
    Motor::MotorCmd cmd{};
    cmd.mode = Motor::ControlMode::MODE_MIT;
    cmd.position = pos_cmd;
    cmd.velocity = vel_cmd;
    cmd.kp = kp;
    cmd.kd = kd;
    cmd.torque = torque_ff;
    DriveDMMotorCmd(motor, fb, cmd, pid_neck_angle_, pid_neck_omega_);
  }

  void SolveGimbal(float ins_pit, float ins_yaw, float ins_pit_gyro,
                   float ins_yaw_gyro, const Motor::Feedback& fb_pit,
                   const Motor::Feedback& fb_yaw, float dt, float& pit_torque,
                   float& yaw_torque)
  {
    const float grav_pit = -param_.pit_lc * std::sin(ins_pit + param_.pit_theta);

    const float yaw_omega_sp = std::clamp(
        pid_yaw_angle_.Calculate(target_yaw_, ins_yaw, dt) + target_yaw_dot_,
        -param_.pid_yaw_angle.out_limit, param_.pid_yaw_angle.out_limit);
    const float fb_yaw_pid = pid_yaw_omega_.Calculate(yaw_omega_sp, ins_yaw_gyro, dt);
    const float ff_yaw_pid = mbc_.GetParam().j_yaw0 * target_yaw_ddot_;
    const float yaw_lim = pid_yaw_omega_.OutLimit();
    yaw_torque = (yaw_lim > 0.0f) ? std::clamp(ff_yaw_pid + fb_yaw_pid, -yaw_lim, yaw_lim)
                                  : (ff_yaw_pid + fb_yaw_pid);

    const float pit_omega_sp = std::clamp(
        pid_pit_angle_.Calculate(target_pit_, ins_pit, dt) + target_pit_dot_,
        -param_.pid_pit_angle.out_limit, param_.pid_pit_angle.out_limit);
    const float fb_pit_pid = pid_pit_omega_.Calculate(pit_omega_sp, ins_pit_gyro, dt);
    const float ff_pit_pid = mbc_.GetParam().j_pit * target_pit_ddot_;
    const float pit_lim = pid_pit_omega_.OutLimit();
    pit_torque = (pit_lim > 0.0f)
                     ? std::clamp(ff_pit_pid + fb_pit_pid + grav_pit, -pit_lim, pit_lim)
                     : (ff_pit_pid + fb_pit_pid + grav_pit);

    if (!mbc_pit_ && !mbc_yaw_)
    {
      return;
    }

    const GimbalMbc::Reference ref{.pit_dot = target_pit_dot_,
                                   .pit_ddot = target_pit_ddot_,
                                   .yaw_dot = target_yaw_dot_,
                                   .yaw_ddot = target_yaw_ddot_};
    float mbc_pit_out = 0.0f;
    float mbc_yaw_out = 0.0f;
    mbc_.Step(dt, target_pit_ - ins_pit, WrapPi(target_yaw_ - ins_yaw), ins_pit,
              ins_pit_gyro, ins_yaw_gyro, fb_pit.abs_angle, fb_yaw.omega, ref, grav_pit,
              mbc_pit_out, mbc_yaw_out);
    if (mbc_pit_)
    {
      pit_torque = mbc_pit_out;
    }
    if (mbc_yaw_)
    {
      yaw_torque = mbc_yaw_out;
    }
    mbc_.Applied(pit_torque, yaw_torque);
  }

  void RunLoop()
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> cmd_suber(param_.gimbal_cmd_topic);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        param_.gimbal_euler_topic);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        param_.gimbal_gyro_topic);

    cmd_suber.StartWaiting();
    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    auto last_step_us = LibXR::Timebase::GetMicroseconds();
    LibXR::MicrosecondTimestamp last_euler_us = 0;
    LibXR::MicrosecondTimestamp last_gyro_us = 0;
    bool has_euler = false;
    bool has_gyro = false;
    bool was_enabled = false;
    bool was_ai = false;
    bool interlock_timeout_logged = false;

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();
      if (cmd_suber.Available())
      {
        cmd_data_ = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }
      if (euler_suber.Available())
      {
        euler_ = euler_suber.GetData();
        has_euler = true;
        last_euler_us = now_us;
        euler_suber.StartWaiting();
      }
      if (gyro_suber.Available())
      {
        gyro_ = gyro_suber.GetData();
        has_gyro = true;
        last_gyro_us = now_us;
        gyro_suber.StartWaiting();
      }

      float dt = (now_us - last_step_us).ToSecondf();
      last_step_us = now_us;
      if (!std::isfinite(dt) || dt <= 0.0f || dt > 0.05f)
      {
        dt = 0.001f;
      }

      const bool yaw_ok = (motor_yaw_.Update() == LibXR::ErrorCode::OK);
      const bool pit_ok = (motor_pit_.Update() == LibXR::ErrorCode::OK);
      const bool neck_ok = (motor_neck_.Update() == LibXR::ErrorCode::OK);
      const auto& fb_yaw = motor_yaw_.GetFeedback();
      const auto& fb_pit = motor_pit_.GetFeedback();
      const auto& fb_neck = motor_neck_.GetFeedback();

      const float ins_yaw = param_.yaw_imu_reverse ? -euler_.Yaw() : euler_.Yaw();
      const float ins_pit = param_.pit_imu_reverse ? -euler_.Pitch() : euler_.Pitch();
      const float ins_yaw_gyro = param_.yaw_imu_reverse ? -gyro_.z() : gyro_.z();
      const float ins_pit_gyro = param_.pit_imu_reverse ? -gyro_.y() : gyro_.y();

      float yaw_rel = WrapPi(fb_yaw.position - param_.yaw_zero);
      float pit_rel = WrapPi(fb_pit.position - param_.pit_zero);
      topic_yaw_angle_.Publish(yaw_rel);
      topic_pit_angle_.Publish(pit_rel);

      const bool euler_fresh =
          has_euler && ((now_us - last_euler_us).ToMillisecond() <= 100U);
      const bool gyro_fresh =
          has_gyro && ((now_us - last_gyro_us).ToMillisecond() <= 100U);
      const bool ins_valid = euler_fresh && gyro_fresh && std::isfinite(ins_yaw) &&
                             std::isfinite(ins_pit) && std::isfinite(ins_yaw_gyro) &&
                             std::isfinite(ins_pit_gyro);
      const bool motors_valid =
          yaw_ok && pit_ok && neck_ok && std::isfinite(fb_yaw.position) &&
          std::isfinite(fb_pit.position) && std::isfinite(fb_neck.position);

      const bool yaw_centered =
          (yaw_rel > param_.yaw_center_lower) && (yaw_rel < param_.yaw_center_upper);
      bool neck_ext_now = motors_valid && ins_valid &&
                          (fb_neck.position > param_.neck_angle_lower) &&
                          (fb_neck.position < param_.neck_angle_upper) &&
                          (ins_pit > param_.pit_min_angle - param_.neck_pit_tolerance) &&
                          (ins_pit < param_.pit_max_angle + param_.neck_pit_tolerance);

      neck_extended_ = neck_ext_now;
      topic_neck_ext_.Publish(neck_ext_now);

      Mode mode_now = Mode::RELAX;
      bool mode_edge = false;
      {
        LibXR::Mutex::LockGuard lock(mutex_);
        mode_now = requested_mode_;
        mode_edge = mode_changed_;
        mode_changed_ = false;
      }

      const bool allow_enable = (mode_now != Mode::RELAX) && motors_valid && ins_valid;

      if (!allow_enable)
      {
        motor_yaw_.Relax();
        motor_pit_.Relax();
        motor_neck_.Relax();
        ResetAllPids();
        mbc_.Reset(ins_valid ? ins_pit : 0.0f, ins_valid ? ins_pit_gyro : 0.0f,
                   ins_valid ? ins_yaw_gyro : 0.0f);
        target_yaw_ = ins_valid ? ins_yaw : 0.0f;
        target_pit_ = ins_valid ? ins_pit : 0.0f;
        neck_ramp_val_ = fb_neck.position;
        neck_ramp_target_ = fb_neck.position;
        yaw_center_ramp_init_ = false;
        was_enabled = false;
        was_ai = false;
        LibXR::Thread::SleepUntil(last_wake, 1);
        continue;
      }

      if (!was_enabled)
      {
        target_yaw_ = ins_yaw;
        target_pit_ = ins_pit;
        neck_ramp_val_ = fb_neck.position;
        neck_ramp_target_ = fb_neck.position;
        yaw_center_ramp_init_ = false;
        interlock_start_ms_ = LibXR::Timebase::GetMilliseconds();
        interlock_timeout_logged = false;
        ResetAllPids();
        mbc_.Reset(ins_pit, ins_pit_gyro, ins_yaw_gyro);
        was_enabled = true;
      }

      if (mode_edge)
      {
        interlock_start_ms_ = LibXR::Timebase::GetMilliseconds();
        interlock_timeout_logged = false;
      }

      target_yaw_dot_ = 0.0f;
      target_yaw_ddot_ = 0.0f;
      target_pit_dot_ = 0.0f;
      target_pit_ddot_ = 0.0f;

      if (mode_now == Mode::NORMAL)
      {
        yaw_center_ramp_init_ = false;
        neck_ramp_target_ = param_.neck_stretch_pos;

        const bool ai_active = (cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL) &&
                               cmd_.GetAIGimbalStatus() && neck_ext_now;

        if (ai_active != was_ai)
        {
          target_yaw_ = ins_yaw;
          target_pit_ = ins_pit;
          was_ai = ai_active;
        }

        if (neck_ext_now)
        {
          if (ai_active)
          {
            const float diff_to_ins = WrapPi(cmd_data_.yaw - ins_yaw);
            if (std::fabs(diff_to_ins) < param_.ai_yaw_safe_gate)
            {
              const float delta_yaw = WrapPi(cmd_data_.yaw - target_yaw_);
              const float max_yaw_step = param_.ai_yaw_rate * dt;
              target_yaw_ += std::clamp(delta_yaw, -max_yaw_step, max_yaw_step);

              const float delta_pit = cmd_data_.pit - target_pit_;
              const float max_pit_step = param_.ai_pit_rate * dt;
              target_pit_ += std::clamp(delta_pit, -max_pit_step, max_pit_step);

              if (std::isfinite(cmd_data_.yaw_dot))
              {
                target_yaw_dot_ = std::clamp(cmd_data_.yaw_dot, -param_.ai_ff_omega_limit,
                                             param_.ai_ff_omega_limit);
              }
              if (std::isfinite(cmd_data_.pit_dot))
              {
                target_pit_dot_ = std::clamp(cmd_data_.pit_dot, -param_.ai_ff_omega_limit,
                                             param_.ai_ff_omega_limit);
              }
              if (std::isfinite(cmd_data_.yaw_ddot))
              {
                target_yaw_ddot_ = std::clamp(cmd_data_.yaw_ddot,
                                              -param_.ai_ff_accel_limit,
                                              param_.ai_ff_accel_limit);
              }
              if (std::isfinite(cmd_data_.pit_ddot))
              {
                target_pit_ddot_ = std::clamp(cmd_data_.pit_ddot,
                                              -param_.ai_ff_accel_limit,
                                              param_.ai_ff_accel_limit);
              }
            }
            else
            {
              target_yaw_ = ins_yaw;
              target_pit_ = ins_pit;
            }
          }
          else
          {
            target_yaw_ += cmd_data_.yaw * param_.manual_yaw_rate * dt;
            target_pit_ += cmd_data_.pit * param_.manual_pit_rate * dt;
          }
        }

        target_pit_ = std::clamp(target_pit_, param_.pit_min_angle, param_.pit_max_angle);
        target_yaw_ = ins_yaw + WrapPi(target_yaw_ - ins_yaw);
      }
      else
      {
        was_ai = false;
        target_pit_ =
            std::clamp(param_.level_pitch, param_.pit_min_angle, param_.pit_max_angle);

        if (!yaw_center_ramp_init_)
        {
          yaw_center_ramp_val_ = WrapPi(ins_yaw - target_yaw_);
          yaw_center_ramp_init_ = true;
        }

        const float center_delta = WrapPi(yaw_rel - yaw_center_ramp_val_);
        const float center_step = param_.yaw_center_rate * dt;
        yaw_center_ramp_val_ += std::clamp(center_delta, -center_step, center_step);
        target_yaw_ = ins_yaw + WrapPi(-yaw_center_ramp_val_);

        const bool pit_leveled =
            std::fabs(ins_pit - target_pit_) < param_.neck_pit_tolerance;
        const uint32_t elapsed_ms =
            (LibXR::Timebase::GetMilliseconds() - interlock_start_ms_).ToMillisecond();
        if (elapsed_ms > param_.interlock_timeout_ms)
        {
          neck_ramp_target_ = neck_ramp_val_;
          if (!interlock_timeout_logged)
          {
            XR_LOG_WARN("NeckGimbal interlock timeout (%u ms), holding neck",
                        static_cast<unsigned>(elapsed_ms));
            interlock_timeout_logged = true;
          }
        }
        else if (mode_now == Mode::STRETCH)
        {
          neck_ramp_target_ = param_.neck_stretch_pos;
        }
        else if (yaw_centered && pit_leveled)
        {
          neck_ramp_target_ = param_.neck_shrink_pos;
        }
        else
        {
          neck_ramp_target_ = neck_ramp_val_;
        }
      }

      const float neck_delta = neck_ramp_target_ - neck_ramp_val_;
      const float neck_step = param_.neck_ramp_rate * dt;
      const float neck_step_applied = std::clamp(neck_delta, -neck_step, neck_step);
      neck_ramp_val_ += neck_step_applied;
      const float neck_vel_cmd = neck_step_applied / dt;

      float pit_torque = 0.0f;
      float yaw_torque = 0.0f;
      SolveGimbal(ins_pit, ins_yaw, ins_pit_gyro, ins_yaw_gyro, fb_pit, fb_yaw, dt,
                  pit_torque, yaw_torque);

      DriveDMMotor(motor_yaw_, fb_yaw, yaw_torque, pid_yaw_angle_, pid_yaw_omega_);
      DriveDMMotor(motor_pit_, fb_pit, pit_torque, pid_pit_angle_, pid_pit_omega_);
      if (param_.neck_mit_kp > 0.0f)
      {
        DriveDMMotorMit(motor_neck_, fb_neck, neck_ramp_val_, neck_vel_cmd,
                        param_.neck_mit_kp, param_.neck_mit_kd, 0.0f);
      }
      else
      {
        const float neck_omega_sp =
            pid_neck_angle_.Calculate(neck_ramp_val_, fb_neck.position, dt);
        const float neck_torque =
            pid_neck_omega_.Calculate(neck_omega_sp, fb_neck.omega, dt);
        DriveDMMotor(motor_neck_, fb_neck, neck_torque, pid_neck_angle_, pid_neck_omega_);
      }

      LibXR::Thread::SleepUntil(last_wake, 1);
    }
  }

  Motor& motor_yaw_;
  Motor& motor_pit_;
  Motor& motor_neck_;
  CMD& cmd_;
  Param param_;

  LibXR::PID<float> pid_yaw_angle_;
  LibXR::PID<float> pid_yaw_omega_;
  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  LibXR::PID<float> pid_neck_angle_;
  LibXR::PID<float> pid_neck_omega_;

  LibXR::Topic topic_yaw_angle_;
  LibXR::Topic topic_pit_angle_;
  LibXR::Topic topic_neck_ext_;

  LibXR::Event gimbal_event_;
  LibXR::Mutex mutex_;
  Mode requested_mode_ = Mode::RELAX;
  Mode desired_active_mode_ = Mode::NORMAL;
  bool kill_active_ = true;
  bool mode_changed_ = false;
  bool neck_extended_ = false;

  CMD::GimbalCMD cmd_data_{};
  LibXR::EulerAngle<float> euler_{};
  Eigen::Matrix<float, 3, 1> gyro_{0.0f, 0.0f, 0.0f};

  float target_yaw_ = 0.0f;
  float target_pit_ = 0.0f;
  float target_yaw_dot_ = 0.0f;
  float target_yaw_ddot_ = 0.0f;
  float target_pit_dot_ = 0.0f;
  float target_pit_ddot_ = 0.0f;
  float yaw_center_ramp_val_ = 0.0f;
  bool yaw_center_ramp_init_ = false;
  float neck_ramp_target_ = 0.0f;
  float neck_ramp_val_ = 0.0f;
  LibXR::MillisecondTimestamp interlock_start_ms_ = 0;

  GimbalMbc mbc_;
  bool mbc_pit_ = false;
  bool mbc_yaw_ = false;

  LibXR::Thread thread_;
};
