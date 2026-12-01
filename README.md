# NeckGimbal

## 1. 模块作用 / Purpose

`NeckGimbal` 是全向步兵的两轴云台（Yaw / Pitch）与 J4310 升降脖子一体化控制模块，运行在 1 ms 固定周期线程内。模块统一调度三颗达妙电机的上电使能/清错/过温失能状态机、基于 IMU 欧拉角与角速度反馈的串级 PID（含自瞄前馈），以及严格的缩颈安全联锁（仅当 Pitch 放平且 Yaw 进入归中窗口且左拨杆未处于 `RELAX` 急停锁存时，才允许脖子斜坡收缩）。

`NeckGimbal` integrates the 2-axis gimbal (Yaw/Pitch) and J4310 lifting neck controller in a 1 ms control loop. It coordinates Damiao motor enable/clear-error/over-temperature FSMs, cascade PID with AI velocity feedforward, a left-switch `RELAX` kill latch (`ENABLE` required to clear), IMU data-freshness supervision, and a retract interlock requiring Pitch leveled and Yaw centered before shrinking the neck.

## 2. 构造接口 / Constructor

```cpp
NeckGimbal(Motor& motor_yaw, Motor& motor_pit, Motor& motor_neck, CMD& cmd,
           uint32_t task_stack_depth = 2048U, const Param& param = {...})
```

### 依赖参数 / Dependencies

- `motor_yaw` (`Motor&`)：Yaw 轴 `Motor` 实例引用（例如 `VanguardDMMotor`）。 / Yaw `Motor` instance reference.
- `motor_pit` (`Motor&`)：Pitch 轴 `Motor` 实例引用。 / Pitch `Motor` instance reference.
- `motor_neck` (`Motor&`)：升降脖子 `Motor` 实例引用。 / Lifting neck `Motor` instance reference.
- `cmd` (`CMD&`)：`QDU-Robomaster/CMD` 指令仲裁模块引用。 / `QDU-Robomaster/CMD` command arbitrator reference.

### 配置参数 / Configuration Parameters (`NeckGimbal::Param`)

> 所有单车标定值均默认 `0.0f` / `false`，由 BSP 的 `User/xrobot.yaml` 注入。 / All per-robot calibrated parameters default to `0.0f` / `false` and must be supplied by the BSP's `User/xrobot.yaml`.

- `task_stack_depth` (`uint32_t`, 默认 `2048U`)：控制线程栈大小 (bytes)。 / Control task stack depth in bytes.
- `pid_yaw_angle` / `pid_yaw_omega` / `pid_pit_angle` / `pid_pit_omega` / `pid_neck_angle` / `pid_neck_omega`：三轴串级角位置与角速度 PID 参数（`GimbalMbc` 失能轴时作为回退环）。 / Cascade outer-angle and inner-rate PID parameters for Yaw, Pitch, and Neck (fallback loop when `GimbalMbc` is disabled for an axis).
- `neck_mit_kp` / `neck_mit_kd` (`float`, 默认 `0.0f`)：脖子 `MODE_MIT` 位置刚度与速度阻尼；`neck_mit_kp > 0` 时启用 MIT 位置+速度控制，否则回退串级 PID。 / Neck `MODE_MIT` position stiffness and damping; uses MIT control when `neck_mit_kp > 0`.
- `yaw_zero` / `pit_zero` (`float`, 默认 `0.0f`)：Yaw / Pitch 电机机械零点偏置 (rad)。 / Mechanical zero angle offsets in radians.
- `pit_min_angle` / `pit_max_angle` / `level_pitch` (`float`, 默认 `0.0f`)：Pitch 限位及缩/伸脖子时的水平目标角 (rad，抬头为正)。 / Pitch limits and leveled Pitch angle in radians (elevation-positive).
- `neck_stretch_pos` / `neck_shrink_pos` / `neck_angle_lower` / `neck_angle_upper` (`float`, 默认 `0.0f`)：脖子展开/收缩位置目标与有效伸出窗口 (rad)。 / Neck stretch/shrink setpoints and extended detection bounds (rad).
- `yaw_center_lower` / `yaw_center_upper` / `neck_pit_tolerance` / `interlock_timeout_ms`：缩颈归中判据与联锁超时阈值 (ms)。 / Centering window tolerances and interlock timeout (ms).
- `ai_ff_omega_limit` / `ai_ff_accel_limit` (`float`, 默认 `8.0f` / `80.0f`)：自瞄前馈角速度 (rad/s) 与角加速度 (rad/s^2) 限幅。 / AI feedforward velocity and acceleration clamps.
- `yaw_imu_reverse` / `pit_imu_reverse` (`bool`, 默认 `false`)：IMU 反馈符号取反开关（默认假定 IMU 原始输出为 FLU，内部对 Pitch / gyro-Y 取反以匹配抬头为正）。 / Sign reversal flags for IMU Yaw/Pitch channels.
- `pit_lc` / `pit_theta` (`float`, 默认 `0.0f`)：Pitch 重力前馈幅值 (N·m) 与重心偏置角 (rad)。 / Pitch gravity compensation amplitude and CoM phase angle.
- `mbc` (`GimbalMbc::Param`, 默认全零关闭)：刚体动力学前馈 + ESO 模型补偿控制参数（`enable_pit` / `enable_yaw` 开启后启用）。 / Rigid-body model feedforward + ESO parameters (`GimbalMbc::Param`).
- `gimbal_cmd_topic` / `gimbal_euler_topic` / `gimbal_gyro_topic` / `yaw_angle_topic` / `pit_angle_topic` / `neck_ext_topic`：订阅与发布 Topic 名称。 / Subscribed and published Topic names.

## 3. Topic

| Topic（默认名） | 方向 / Direction | 类型 / Type | 含义 / Meaning |
| --- | --- | --- | --- |
| `gimbal_cmd` | Subscribe | `CMD::GimbalCMD` | 手操速率或自瞄目标角度与前馈角速度 / Manual rates or AI setpoints & feedforward rates |
| `gimbal_euler` | Subscribe | `LibXR::EulerAngle<float>` | AHRS 欧拉角（100 ms 超时保护）/ AHRS Euler angles (100 ms freshness check) |
| `gimbal_gyro` | Subscribe | `Eigen::Matrix<float, 3, 1>` | IMU 角速度 (rad/s)（100 ms 超时保护）/ IMU angular velocity in rad/s |
| `yawmotor_angle` | Publish | `float` | Yaw 相对零点角度 (rad) / Yaw angle relative to zero (rad) |
| `pitchmotor_angle` | Publish | `float` | Pitch 相对零点角度 (rad) / Pitch angle relative to zero (rad) |
| `neck_extended` | Publish | `bool` | 脖子伸出且姿态在安全允许区标志 / Neck extended and posture safe flag |

## 4. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/NeckGimbal
    id: gimbal
    args:
      - motor_yaw: motor_yaw
      - motor_pit: motor_pit
      - motor_neck: motor_neck
      - cmd: cmd
      - task_stack_depth: 2048
      - param: '{}'
```

> 通过 `EventBinder` 将左拨杆下段绑定至 `NeckGimbal::Mode::RELAX`、中/上段绑定至 `NeckGimbal::Mode::ENABLE`、右拨杆绑定至 `NORMAL`/`STRETCH`/`SHRINK`。

## 5. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`QDU-Robomaster/Motor@same-or-dev`、`QDU-Robomaster/CMD@same-or-dev`、`LibXR`；运行前需先构造 `MadgwickAHRS` 与 `CMD` 以创建对应 Topic。
- **硬件要求 / Hardware requirements**：三颗配置完成的 CAN `Motor`（Yaw / Pitch / Neck）及提供 100 Hz+ 姿态与角速度的 `BMI088` + `MadgwickAHRS`。
