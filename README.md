# NeckGimbal

两轴云台与 J4310 升降脖子一体化控制模块：DM 状态机、模型补偿控制与缩颈归中安全联锁 / Integrated 2-axis gimbal and J4310 lifting neck controller with DM state FSM, model-based control and retract-centering interlock

## 1. 模块作用 / Purpose

`NeckGimbal` 是面向带有 J4310 升降脖子机构的两轴云台控制模块，运行在 1 ms 固定周期线程内。模块统一调度 Yaw、Pitch 与 Neck 三颗达妙电机的上电使能、清错与过温失能状态机，完成基于 IMU 欧拉角与角速度的云台闭环控制（串级 PID 或 `GimbalMbc` 刚体模型前馈与扩张状态观测器 ESO），并执行严格的缩颈安全联锁。

构造时，模块将 `CMD` 的失控与重新上电控制事件（`CMD_EVENT_LOST_CTRL`、`CMD_EVENT_START_CTRL`）绑定至 `Mode::RELAX`，并在自身的 `LibXR::Event` 上注册 `RELAX`、`NORMAL`、`STRETCH`、`SHRINK` 与 `ENABLE` 五个模式事件，同时创建 1 ms 周期线程 `NeckGimbal`。

`NeckGimbal` is a control Module for a 2-axis gimbal paired with a J4310 lifting neck actuator, running in a 1 ms periodic thread. It coordinates the Damiao motor enable, error-clear, and thermal-disable state machines for Yaw, Pitch, and Neck, executes closed-loop gimbal control from IMU Euler angles and angular rates (via cascade PID or `GimbalMbc` rigid-body feedforward with an extended state observer, ESO), and enforces a retract-centering safety interlock.

Upon construction, the Module binds `CMD` lost-control and start-control events (`CMD_EVENT_LOST_CTRL` and `CMD_EVENT_START_CTRL`) to `Mode::RELAX`, registers `RELAX`, `NORMAL`, `STRETCH`, `SHRINK`, and `ENABLE` on its `LibXR::Event`, and creates the 1 ms thread `NeckGimbal`.

## 2. 控制路径与约定 / Control Paths and Conventions

### 2.1 模式状态机与安全联锁 / Mode FSM and Safety Interlocks

模式裁决：`RELAX` 触发 `kill_active_` 急停锁存，屏蔽右拨杆模式切换直至收到 `ENABLE`。`NORMAL`、`STRETCH` 与 `SHRINK` 始终刷新 `desired_active_mode_`，在解除锁存后立即生效。若模式为 `RELAX`、任一电机 `Update()` 失败或反馈位置非有限值，或 IMU 欧拉角/陀螺仪超过 100 ms 未更新，三颗电机统一执行 `Relax()`，复位 PID 与 `GimbalMbc` 状态，并将目标角度与脖子斜坡同步至当前反馈位置以实现无扰重使能。

达妙电机驱动路径：当电机温度 `fb.temp > 90.0` ℃ 时复位该轴双环 PID 并下发 `Disable()`；当 `fb.state == 0` 时下发 `Enable()`；当 `fb.state != 1` 时下发 `ClearError()`；仅当 `fb.state == 1` 时下发力矩或 MIT 控制命令。

缩颈联锁与姿态保护：在 `STRETCH` 与 `SHRINK` 模式下，Pitch 目标钳位至 `level_pitch`，Yaw 通过 `yaw_center_ramp_val_` 以 `yaw_center_rate` 斜坡归中至底盘零点（`yaw_rel == 0`）。联锁计时器 `interlock_start_ms_` 在使能上升沿及模式切换边沿复位；超时（`interlock_timeout_ms`）后保持 `neck_ramp_val_`。在超时前，`STRETCH` 直接将脖子目标设至 `neck_stretch_pos`；`SHRINK` 仅在 Yaw 进入归中窗口（`yaw_center_lower < yaw_rel < yaw_center_upper`）且 Pitch 放平（`|ins_pit - target_pit_| < neck_pit_tolerance`）时才允许斜坡收缩至 `neck_shrink_pos`。仅当 `neck_extended` 为真（脖子位于伸出窗口且 Pitch 处于安全俯仰区间）时，`NORMAL` 模式才响应云台速率或自瞄指令。

Mode arbitration: `RELAX` sets the `kill_active_` latch and defers right-switch mode transitions until `ENABLE` arrives. `NORMAL`, `STRETCH`, and `SHRINK` always update `desired_active_mode_` and take effect once unlatched. Whenever the mode is `RELAX`, any motor `Update()` fails or reports a non-finite position, or IMU Euler/gyro data ages beyond 100 ms, all three motors execute `Relax()`, PIDs and `GimbalMbc` reset, and targets track current measurements for bumpless re-enable.

Damiao motor state path: if `fb.temp > 90.0` degC, the axis PIDs reset and `Disable()` is issued; if `fb.state == 0`, `Enable()` is issued; if `fb.state != 1`, `ClearError()` is issued; control commands are transmitted only when `fb.state == 1`.

Retract interlock and posture gate: in `STRETCH` and `SHRINK`, Pitch is clamped to `level_pitch` and Yaw ramps smoothly toward chassis zero (`yaw_rel == 0`) through `yaw_center_ramp_val_` at `yaw_center_rate`. `interlock_start_ms_` resets on enable rising edges and mode transitions; exceeding `interlock_timeout_ms` holds `neck_ramp_val_`. Before timeout, `STRETCH` commands `neck_stretch_pos` directly, whereas `SHRINK` commands `neck_shrink_pos` only when Yaw is inside `(yaw_center_lower, yaw_center_upper)` and `|ins_pit - target_pit_| < neck_pit_tolerance`. `NORMAL` updates gimbal targets from OP or AUTO commands only while `neck_extended` is true.

### 2.2 控制路径与坐标约定 / Control Paths and Coordinate Conventions

坐标系与指令路径：Pitch 采用标准 FLU 约定（抬头为负、低头为正），`pit_imu_reverse` 与 `yaw_imu_reverse` 默认均为 `false`，直接使用 FLU 坐标系下的 IMU 欧拉角与陀螺仪角速度；若电机与 IMU 反向，则在电机配置中设置 `reverse: true`。在 `NORMAL` 模式下，当 `CMD` 处于 `CMD_AUTO_CTRL`、`GetAIGimbalStatus()` 为真且 `neck_extended` 为真时进入 AUTO 自瞄路径，否则进入 OP 手操路径（模式边沿将目标同步至当前 IMU 姿态）。AUTO 路径在 `|WrapPi(cmd_data_.yaw - ins_yaw)| < ai_yaw_safe_gate` 时按 `ai_yaw_rate` / `ai_pit_rate` 斜坡跟踪，并对有限前馈角速度 `yaw_dot` / `pit_dot`（`ai_ff_omega_limit`）与角加速度 `yaw_ddot` / `pit_ddot`（`ai_ff_accel_limit`）限幅；超出安全门限时保持当前实际姿态。OP 路径按 `manual_yaw_rate` 与 `manual_pit_rate` 对遥控输入积分。

双轴闭环与脖子执行器切换：`SolveGimbal` 首先计算静态重力偏置前馈 `grav_pit = -pit_lc * sin(ins_pit + pit_theta)`、串级 PID 基准输出以及惯性加速度前馈。当 `mbc.enable_pit` 或 `mbc.enable_yaw` 为真且 `GimbalMbc::Valid(param.mbc)` 通过时，调用 `GimbalMbc::Step()` 计算基于刚体动力学与二阶 ESO 的控制力矩并覆盖对应使能轴，随后通过 `mbc_.Applied(pit_torque, yaw_torque)` 回告最终下发力矩以保持 PID/MBC 切换时的观测器连续性。升降脖子由斜坡位置 `neck_ramp_val_` 与速度前馈 `neck_vel_cmd` 驱动：当 `neck_mit_kp > 0.0f` 时下发 `MODE_MIT` 阻抗指令，当 `neck_mit_kp == 0.0f`（含 `neck_mit_kp == 0.0f` 且 `neck_mit_kd == 0.0f`）时回退至 `pid_neck_angle_` 与 `pid_neck_omega_` 串级 PID 力矩控制。

Coordinate convention and reference paths: Pitch follows the strict FLU convention (nose-up negative, nose-down positive), with `pit_imu_reverse` and `yaw_imu_reverse` defaulting to `false` to consume FLU IMU Euler angles and gyro rates directly; motor sign mismatches are resolved via `reverse: true` on the motor instance. In `NORMAL`, the AUTO path activates when `CMD` is in `CMD_AUTO_CTRL`, `GetAIGimbalStatus()` is true, and `neck_extended` holds; otherwise the OP path runs (with bumpless target seeding on transitions). The AUTO path verifies `|WrapPi(cmd_data_.yaw - ins_yaw)| < ai_yaw_safe_gate`, slew-limits targets by `ai_yaw_rate` and `ai_pit_rate`, and clamps finite feedforwards by `ai_ff_omega_limit` and `ai_ff_accel_limit`; inputs outside the gate hold the current pose. The OP path integrates remote inputs scaled by `manual_yaw_rate` and `manual_pit_rate`.

Dual-axis closed loop and neck actuation switch: `SolveGimbal` computes the gravity bias feedforward `grav_pit = -pit_lc * sin(ins_pit + pit_theta)`, cascade PID baseline torques, and inertia acceleration feedforward. When `mbc.enable_pit` or `mbc.enable_yaw` is enabled and `GimbalMbc::Valid(param.mbc)` holds, `GimbalMbc::Step()` computes rigid-body feedforward plus 2nd-order ESO torques to override the enabled axes, and `mbc_.Applied(pit_torque, yaw_torque)` feeds back the final torques so ESO state remains continuous across PID/MBC transitions. The lifting neck tracks the ramped position `neck_ramp_val_` and velocity `neck_vel_cmd`, issuing `MODE_MIT` commands when `neck_mit_kp > 0.0f` and falling back to `pid_neck_angle_` and `pid_neck_omega_` cascade PID torque control when `neck_mit_kp == 0.0f` (including `neck_mit_kp == 0.0f && neck_mit_kd == 0.0f`).

### 2.3 动力学辨识与 MBC 参数整定 / Dynamics Identification and MBC Tuning

上电验证顺序：先置 `mbc.enable_pit = false`、`mbc.enable_yaw = false` 与 `pit_lc = 0`，在纯串级 PID 下核对遥控、IMU 与电机正方向一致；随后辨识并填入重力补偿 `pit_lc` 与 `pit_theta` 确认低增益前馈方向；最后逐轴启用 `mbc.enable_pit` 与 `mbc.enable_yaw`。

离线采数后在标准 FLU 坐标系下按以下模型做最小二乘辨识：

1. 重力前馈（静态力矩平衡）：在多个 Pitch 角度悬停采数并拟合
   $$\tau_g(\theta) = -\text{pit\_lc} \cdot \sin(\theta + \text{pit\_theta})$$
2. Pitch 惯量与摩擦：减去重力前馈后做正弦扫频或梯形变速运动并拟合
   $$\tau_{\text{pit}} - \tau_g(\theta) = j_{\text{pit}} \ddot{\theta} + \text{pit\_b}\,\dot{\theta} + \text{pit\_tc}\tanh\!\left(\frac{\dot{\theta}}{\text{fric\_eps}}\right)$$
3. Yaw 姿态相关惯量与摩擦：在多个固定 Pitch 角度下做 Yaw 加减速扫描并拟合
   $$J_{\text{yaw}}(\theta) = j_{\text{yaw0}} + j_{\text{yaw\_c2}}\cos(2\theta) + j_{\text{yaw\_s2}}\sin(2\theta)$$
   $$\tau_{\text{yaw}} = J_{\text{yaw}}(\theta)\ddot{\psi} + J'_{\text{yaw}}(\theta)\dot{\theta}\dot{\psi} + \text{yaw\_b}\,\dot{\psi} + \text{yaw\_tc}\tanh\!\left(\frac{\dot{\psi}}{\text{fric\_eps}}\right)$$

耦合与底盘剥离选项：`coupling = true` 开启离心与科氏项；`pit_yaw_acc`（惯性积反作用系数 $-k_x$）默认 `0.0f`，按实测显著程度填入；`base_tau`（典型 `0.03f` s，置 `0.0f` 关闭）用于一阶低通估计底盘运动角速度并从关节摩擦参考中剥离。模型补偿后两轴近似单位双积分器，增益按期望自然频率 $\omega_n$ 与阻尼比 $\zeta$ 设定：

$$\text{kp} = \omega_n^2, \qquad \text{kd} = 2\zeta\omega_n$$

典型参数范围：$\omega_n = 18\text{–}22\text{ rad/s}$、$\zeta = 0.8$ 对应 $\text{kp} = 324\text{–}484$、$\text{kd} = 28.8\text{–}35.2$；`pit_wmax` / `yaw_wmax` 典型取 `6.0` / `8.0` rad/s；ESO 带宽 `wo` 从 `20–25 rad/s` 起步（典型 `30–35 rad/s`，上限 `300 rad/s`）；`fric_eps` 取 `0.10–0.20` rad/s。

Bring-up order: verify RC, IMU, and motor signs in cascade PID mode (`mbc.enable_pit = false`, `mbc.enable_yaw = false`, `pit_lc = 0`), then calibrate and verify gravity compensation (`pit_lc`, `pit_theta`), and finally enable `mbc.enable_pit` and `mbc.enable_yaw` one axis at a time.

Offline least-squares identification in the strict FLU frame uses the three models above: static gravity torque $\tau_g(\theta)$, Pitch inertia and friction $(\text{j\_pit}, \text{pit\_b}, \text{pit\_tc})$, and Pitch-dependent Yaw inertia and friction $(J_{\text{yaw}}(\theta), \text{yaw\_b}, \text{yaw\_tc})$.

Coupling and base-rate options: `coupling = true` enables centrifugal and Coriolis terms, `pit_yaw_acc` ($-k_x$) defaults to `0.0f`, and `base_tau` (typically `0.03f` s, `0.0f` disabled) low-passes the base angular rate to subtract it from the joint friction reference. After model compensation, gains decouple from inertia as $\text{kp} = \omega_n^2$ and $\text{kd} = 2\zeta\omega_n$ (for example $\omega_n = 18\text{–}22\text{ rad/s}$ and $\zeta = 0.8$ yield $\text{kp} = 324\text{–}484$ and $\text{kd} = 28.8\text{–}35.2$), with typical `pit_wmax`/`yaw_wmax` of `6.0`/`8.0` rad/s, ESO bandwidth `wo` starting at `20–25` rad/s (typically `30–35` rad/s, capped at `300` rad/s), and `fric_eps` in `0.10–0.20` rad/s.

## 3. 构造接口 / Constructor

```cpp
NeckGimbal(Motor& motor_yaw, Motor& motor_pit, Motor& motor_neck, CMD& cmd,
           uint32_t task_stack_depth = 2048U, const Param& param = {...})
```

依赖：

- `motor_yaw`：`Motor&`，Yaw 轴电机实例（例如 `VanguardDMMotor`）。
- `motor_pit`：`Motor&`，Pitch 轴电机实例。
- `motor_neck`：`Motor&`，升降脖子电机实例。
- `cmd`：`CMD&`，指令仲裁模块实例。

配置参数（默认标定值均为 `0.0f` 或 `false`，由 `User/xrobot.yaml` 注入）：

- `task_stack_depth`：`uint32_t`，控制线程栈大小 (bytes)，默认 `2048U`。
- `param.pid_yaw_angle`、`pid_yaw_omega`、`pid_pit_angle`、`pid_pit_omega`、`pid_neck_angle`、`pid_neck_omega`：`LibXR::PID<float>::Param`，三轴串级角位置与角速度 PID 参数（`pid_yaw_angle.cycle` 默认 `true`，其余默认 `false`）。
- `param.neck_mit_kp`、`neck_mit_kd`：`float`，脖子 `MODE_MIT` 位置刚度与速度阻尼，默认 `0.0f`；`neck_mit_kp > 0.0f` 时启用 MIT 模式，`0.0f` 时使用串级 PID。
- `param.yaw_zero`、`pit_zero`：`float`，Yaw 与 Pitch 机械零点偏置 (rad)，默认 `0.0f`。
- `param.pit_max_angle`、`pit_min_angle`、`level_pitch`：`float`，Pitch 限位及缩/伸脖子时的水平目标角 (rad)，默认 `0.0f`。
- `param.neck_stretch_pos`、`neck_shrink_pos`、`neck_angle_upper`、`neck_angle_lower`：`float`，脖子展开/收缩位置目标与伸出判定窗口 (rad)，默认 `0.0f`。
- `param.neck_pit_tolerance`、`yaw_center_upper`、`yaw_center_lower`：`float`，Pitch 容差（默认 `0.03f` rad）与 Yaw 归中窗口上下限（默认 `0.0f` rad）。
- `param.yaw_center_rate`、`neck_ramp_rate`：`float`，Yaw 归中与脖子升降斜坡速率 (rad/s)，默认 `3.0f`。
- `param.manual_yaw_rate`、`manual_pit_rate`：`float`，手操 Yaw 与 Pitch 最大速率 (rad/s)，默认 `3.0f` 与 `1.5f`。
- `param.ai_yaw_rate`、`ai_pit_rate`、`ai_yaw_safe_gate`、`ai_ff_omega_limit`、`ai_ff_accel_limit`：`float`，自瞄追踪限速（默认 `8.0f`、`2.5f` rad/s）、Yaw 跳变安全门限（默认 `1.5708f` rad）、前馈角速度限幅（默认 `8.0f` rad/s）与角加速度限幅（默认 `80.0f` rad/s^2）。
- `param.pit_imu_reverse`、`yaw_imu_reverse`：`bool`，Pitch 与 Yaw IMU 反馈符号反转标志，默认 `false`。
- `param.interlock_timeout_ms`：`uint32_t`，缩/伸脖子联锁超时阈值 (ms)，默认 `5000U`。
- `param.pit_lc`、`pit_theta`：`float`，Pitch 重力前馈幅值 (N·m) 与重心偏置角 (rad)，默认 `0.0f`。
- `param.mbc`：`GimbalMbc::Param`，刚体动力学前馈与 ESO 参数结构体，默认全 `0.0f` / `false`。
- `param.gimbal_cmd_topic`、`gimbal_euler_topic`、`gimbal_gyro_topic`、`yaw_angle_topic`、`pit_angle_topic`、`neck_ext_topic`：`const char*`，订阅与发布 Topic 名称。
- `param.thread_priority`：`LibXR::Thread::Priority`，控制线程优先级，默认 `LibXR::Thread::Priority::HIGH`。

Dependencies:

- `motor_yaw`: `Motor&`, Yaw axis motor instance (such as `VanguardDMMotor`).
- `motor_pit`: `Motor&`, Pitch axis motor instance.
- `motor_neck`: `Motor&`, lifting neck motor instance.
- `cmd`: `CMD&`, command arbitration module instance.

Configuration parameters (calibrated fields default to `0.0f` or `false` and are supplied in `User/xrobot.yaml`):

- `task_stack_depth`: `uint32_t`, control thread stack size in bytes, default `2048U`.
- `param.pid_yaw_angle`, `pid_yaw_omega`, `pid_pit_angle`, `pid_pit_omega`, `pid_neck_angle`, `pid_neck_omega`: `LibXR::PID<float>::Param`, cascade outer-angle and inner-rate PID parameters (`pid_yaw_angle.cycle` defaults to `true`, others `false`).
- `param.neck_mit_kp`, `neck_mit_kd`: `float`, neck `MODE_MIT` stiffness and damping, default `0.0f`; `neck_mit_kp > 0.0f` selects MIT mode and `0.0f` selects cascade PID.
- `param.yaw_zero`, `pit_zero`: `float`, Yaw and Pitch mechanical zero offsets (rad), default `0.0f`.
- `param.pit_max_angle`, `pit_min_angle`, `level_pitch`: `float`, Pitch angle limits and leveled target angle (rad), default `0.0f`.
- `param.neck_stretch_pos`, `neck_shrink_pos`, `neck_angle_upper`, `neck_angle_lower`: `float`, neck stretch/shrink targets and extended window bounds (rad), default `0.0f`.
- `param.neck_pit_tolerance`, `yaw_center_upper`, `yaw_center_lower`: `float`, Pitch tolerance (default `0.03f` rad) and Yaw centering bounds (default `0.0f` rad).
- `param.yaw_center_rate`, `neck_ramp_rate`: `float`, Yaw centering and neck motion ramp rates (rad/s), default `3.0f`.
- `param.manual_yaw_rate`, `manual_pit_rate`: `float`, manual Yaw and Pitch rate scales (rad/s), default `3.0f` and `1.5f`.
- `param.ai_yaw_rate`, `ai_pit_rate`, `ai_yaw_safe_gate`, `ai_ff_omega_limit`, `ai_ff_accel_limit`: `float`, AI slew limits (default `8.0f`, `2.5f` rad/s), Yaw safety gate (default `1.5708f` rad), feedforward velocity clamp (default `8.0f` rad/s), and feedforward acceleration clamp (default `80.0f` rad/s^2).
- `param.pit_imu_reverse`, `yaw_imu_reverse`: `bool`, Pitch and Yaw IMU sign reversal flags, default `false`.
- `param.interlock_timeout_ms`: `uint32_t`, neck extend/retract interlock timeout (ms), default `5000U`.
- `param.pit_lc`, `pit_theta`: `float`, Pitch gravity compensation amplitude (N·m) and CoM phase angle (rad), default `0.0f`.
- `param.mbc`: `GimbalMbc::Param`, rigid-body model feedforward and ESO parameters, defaulting to all `0.0f` / `false`.
- `param.gimbal_cmd_topic`, `gimbal_euler_topic`, `gimbal_gyro_topic`, `yaw_angle_topic`, `pit_angle_topic`, `neck_ext_topic`: `const char*`, subscribed and published Topic names.
- `param.thread_priority`: `LibXR::Thread::Priority`, control thread priority, default `LibXR::Thread::Priority::HIGH`.

## 4. Topic

| Topic（默认名） | 方向 | 类型 | 说明 |
| --- | --- | --- | --- |
| `gimbal_cmd` | 订阅 | `CMD::GimbalCMD` | 手操速率或自瞄目标角度与前馈角速度/角加速度 |
| `gimbal_euler` | 订阅 | `LibXR::EulerAngle<float>` | AHRS 欧拉角（100 ms 新鲜度校验） |
| `gimbal_gyro` | 订阅 | `Eigen::Matrix<float, 3, 1>` | IMU 角速度 (rad/s)（100 ms 新鲜度校验） |
| `yawmotor_angle` | 发布 | `float` | Yaw 相对机械零点角度 (rad) |
| `pitchmotor_angle` | 发布 | `float` | Pitch 相对机械零点角度 (rad) |
| `neck_extended` | 发布 | `bool` | 脖子伸出到位且 Pitch 在安全区间标志 |

| Topic (default name) | Direction | Type | Meaning |
| --- | --- | --- | --- |
| `gimbal_cmd` | Subscribe | `CMD::GimbalCMD` | Manual rates or AI setpoints and feedforward derivatives |
| `gimbal_euler` | Subscribe | `LibXR::EulerAngle<float>` | AHRS Euler angles (100 ms freshness check) |
| `gimbal_gyro` | Subscribe | `Eigen::Matrix<float, 3, 1>` | IMU angular velocity in rad/s (100 ms freshness check) |
| `yawmotor_angle` | Publish | `float` | Yaw angle relative to mechanical zero (rad) |
| `pitchmotor_angle` | Publish | `float` | Pitch angle relative to mechanical zero (rad) |
| `neck_extended` | Publish | `bool` | Neck extended and Pitch posture safe flag |

## 5. 配置示例 / Configuration Example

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

在配置中通过 `EventBinder` 将左拨杆下段绑定至 `NeckGimbal::Mode::RELAX`、中段和上段绑定至 `NeckGimbal::Mode::ENABLE`、右拨杆绑定至 `NORMAL`、`STRETCH` 与 `SHRINK`。

In the Configuration, `EventBinder` maps the left switch bottom position to `NeckGimbal::Mode::RELAX`, middle and top positions to `NeckGimbal::Mode::ENABLE`, and right switch positions to `NORMAL`, `STRETCH`, and `SHRINK`.

## 6. 依赖与硬件 / Dependencies and Hardware

依赖模块：`QDU-Robomaster/Motor@same-or-dev`、`QDU-Robomaster/CMD@same-or-dev`、`LibXR`。

硬件与运行要求：三颗配置完成的 CAN `Motor`（Yaw、Pitch、Neck），以及先于本模块构造并持续发布 100 Hz 以上 `gimbal_euler` 与 `gimbal_gyro` 的 `MadgwickAHRS` 与 `CMD` 实例。

Module dependencies: `QDU-Robomaster/Motor@same-or-dev`, `QDU-Robomaster/CMD@same-or-dev`, and `LibXR`.

Hardware and runtime requirements: three configured CAN `Motor` actuators (Yaw, Pitch, Neck), along with `MadgwickAHRS` and `CMD` instances constructed prior to `NeckGimbal` and publishing `gimbal_euler` and `gimbal_gyro` at 100 Hz or higher.
