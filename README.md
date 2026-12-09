# CoralPlacer9993 (Team 9993)

基于 `2026pracitise_9993-main` 的硬件配置与 `2026Rebuilt-Offseason-main` 的单 Command 状态机规范新建的 FRC 2026 项目，队号配置为 `9993`。完整保留了原项目的底盘、全部机构与传感器参数以及吸球/视觉融合功能，并在单个 Command 内部用显式状态机实现了完整的 Coral 放置与吸取控制。

## 硬件配置（与原车一致）

- **Swerve 底盘**：`TunerConstants` + `CommandSwerveDrivetrain`（Drive `2,6,5,8`、Steer `3,15,4,7`、CANcoder `9,14,10,13`、Pigeon2 `50`）
- **Pivot**：CAN ID `20`（主）、`21`/`22`（从），齿比 `120.83`
- **Extension**：CAN ID `23`（主）、`24`/`25`（从），齿比 `(32/16)*(40/26)*(50/20)*(62/76)`，卷筒直径 `0.032549 m`，级联倍数 `2.0`
- **Wrist**：CAN ID `51`，齿比 `(50/9)*(38/12)*(38/12)`
- **Intake**：`IntakeLeft` `53` / `IntakeRight` `52` / `IntakeHorizontal` `54`
- **CANrange**：`BackMiddle` `60` / `FrontMiddle` `61` / `Left` `62` / `Right` `59`

## 状态机命令组织（对齐 `2026Rebuilt-Offseason-main` 规范）

- `commands/ScoreCoralCommand/`：
  - `ScoreCoralCommandConstants`：集中定义 `CoralLevel`（`L2`、`L2_BACK`、`L3`、`L4` 的位姿、吐球电压与先缩回标志）、安全伸臂角度区间、以及 `STOW` 位姿和超时参数。
  - `ScoreCoralCommand`：单 Command 维护内部状态机 `RETRACT_FOR_PIVOT / PIVOT_BEFORE_EXTEND -> AIM -> READY -> EJECT -> STOW_EXTENSION -> STOW_ARM -> DONE`。目标档位与吐球方向都在命令内部传递，不使用工厂类或 `SequentialCommandGroup`，同时支持手控点按模式与自动模式。
- `commands/IntakeInCommand/`：
  - `IntakeInCommandConstants` 与 `IntakeInCommand`：内部维护 `RETRACT_FOR_INTAKE -> INTAKING -> HOLDING -> RETRACTING -> DONE` 状态机，检测到 Coral 后锁存停滚轮抬臂，松键收回时同样等 `Pivot` 抬过 `20°` 离地后再收 `Wrist`。
- `subsystems/vision/`、`commands/AlignToCoralCommand/`、`commands/AutoScoreCoralCommand/` 与 `commands/StowArmCommand/`：
  - `Vision` + `VisionConstants`：负责 Limelight 心跳断连门控（断连自动清空旧观测）、基于 `rawfiducials`（不依赖 `.fmap`）的单 Tag 模糊度门控、`targetpose_robotspace` 轴向解析与场坐标投影，并提供 `ENABLE_MEGATAG1_ODOMETRY_FUSION` 开关（练习室自由摆木箱默认 `false` 避免与陀螺仪坐标系打架；正式赛场对齐 `.fmap` 后改 `true` 即可启用 `DISTANCE_TO_XY_STD_DEV` 距离置信度查表融合）。
  - `CoralTargetController` + `AlignToCoralCommand`：共享的视觉目标锁定与底盘对准控制器（历史位姿采样、偏角未摆正前平滑外退预对准防斜撞、近距 `0.35 m` 与 `HOLDING` 锁轮期冻结视觉刷新、有符号二维向量梯形制动包络 + 二维加速度限幅控制）。
  - `AutoScoreCoralCommand` + `AutoScoreCoralCommandConstants`：单 Command 全自动放序列状态机 `RETRACT_BEFORE_APPROACH -> WAIT_FOR_TAG -> APPROACHING -> EJECTING -> STOW_EXTENSION -> STOW_ARM -> DONE`，支持 `L2 / L3` 档位与 `LT` 左支杆 / `RT` 右支杆并行对准、滞回伸臂、自动吐球（含实用容差、`0.8 s` 带 `Wrist` 上限的稳定兜底与 `2.5 s` 锁轮等待独立超时退收）、`0.35 m` 冻结区前丢 Tag 自动退手控收臂、缩臂期间主动接管锁存 `Pivot`/`Wrist` 防追旧目标、`Extension` 反馈失联禁转 `Pivot`、堵转三轴同步停机、收回途中重触发与边撤边收。
  - `StowArmCommand`：安全收臂状态机（先停全组滚轮含 `IntakeHorizontal` 并缩 `Extension`，低位带滞回 Brake 锁刹防 `kG` 顶出，抬 `Pivot >= 20°` 离地后收 `Wrist`；真实伸出超时禁转 `Pivot`、全部抬臂/收臂命令共享 `Pivot` 堵转 `0.6 s` 自动停机保护与超时未到位停机保护），供 `Robot.teleopInit()` 安全归位使用。

## 手柄按键（Xbox Controller 0）

- **左摇杆 / 右摇杆 X**：场坐标底盘平移 / 旋转
- **POV Up**：将当前车头方向校准为操作手正前方（`seedFieldCentric()`，红蓝联盟自动适配，Disabled 下可用；全自动放球期间屏蔽防误触打断）
- **POV Left / POV Right**：切换全自动放序列预设档位为 **`L2` / `L3`**（默认 `L2`，Disabled 下也可切换并在 Dashboard 显示 `AutoScore/SelectedLevel`）
- **Left Trigger / Right Trigger（按住）**：`AutoScoreCoralCommand` 执行 **左支杆 / 右支杆** 全自动放序列（视觉对准 + 并行预抬/伸展 + 到位自动吐球 + 自动安全收回；未锁 Tag、缩臂、收回或中途松手均立即交还手控底盘并停滚轮安全分步收回，收回途中再次按下同侧扳机可立即重触发）
- **Left Bumper（按住）**：`IntakeInCommand` 吸取 Coral（仅在按下瞬间校验安全联锁，举高伸臂态屏蔽且不预排队延迟下砸）
- **A / X / B / Y（点按）**：启动手动点按 `ScoreCoralCommand`（`L2` / `L2_BACK` / `L3` / `L4`）并展开保持（便于原地单测三轴梯形曲线或应急手控）
- **Right Bumper（按住并松开）**：在展开状态下按住吐球，松开后自动执行 `STOW_EXTENSION -> STOW_ARM` 安全分步收回
- **方向键 下 (POV Down)**：中途取消放置并安全分步收回至 `STOW`

## 代码阅读顺序

1. `src/main/java/frc/robot/Robot.java`：生命周期入口（AdvantageKit 初始化、每周期先刷新视觉再调度命令、切遥控时安全抬臂）。
2. `src/main/java/frc/robot/RobotContainer.java`：子系统装配、手柄按键绑定与吸球安全联锁。
3. `src/main/java/frc/robot/commands/`：核心状态机命令（`AutoScoreCoralCommand`、`ScoreCoralCommand`、`IntakeInCommand`、`StowArmCommand`、`AlignToCoralCommand`）及共享控制器 `CoralTargetController`。
4. `src/main/java/frc/robot/subsystems/`：底盘（`CommandSwerveDrivetrain`）、视觉（`vision/`）与各机械机构/传感器。

## 调参速查与部署注意

- **测试限速位置（上正式赛场前可按需恢复）**：
  - 底盘手控倍率：`RobotContainer.java` 中 `DRIVE_SPEED_SCALE`（`0.35`）、`ROTATION_SPEED_SCALE`（`0.40`）。
  - 视觉自动对准限速与 PID：`AlignToCoralCommandConstants.java`（第一档 1/2 速上限 `1.5 m/s`、`2.6 m/s²`、`2.2 rad/s`）。
  - 机构 Motion Magic 速度：`PivotConstants.java`（`0.15 / 0.55 / 4.0`）、`ExtensionConstants.java`（`1.05 / 3.2 / 24.0`）、`WristConstants.java`（`0.75 / 1.5 / 12.0`）。
  - 吐球电压：`IntakeConstants.java` 中 `EJECT_FORWARD_VOLTS` / `EJECT_REVERSE_VOLTS`（当前 `±5.5V`）。
  - 梯形曲线回放与 CAN 2.0 负载管理：闭环电机子系统日志以 `10 Hz` 采样 `closedLoopReferenceRad` / `closedLoopReferenceSlopeRadPerSec` / `closedLoopErrorRad`，3 颗开环滚轮已通过 `withOpenLoopOnly()` 关闭无用 `50 Hz` 位置/速度帧，全车设备以 `0.0 Hz` 关闭未订阅底噪帧，4 颗并联从电机（`Pivot 21/22`、`Extension 24/25`）以 `4 Hz` 监控断连、温度与电流并上报 Alert。
- **队号与 Limelight 网络**：
  - `.wpilib/wpilib_preferences.json` 当前队号为 `9993`，若部署到其他队号车辆需同步修改。
  - 在非标准 FRC Radio 子网（如 `192.168.3.x` 练习室路由器）下，需在 Limelight Web 界面设置 `Custom NT Server IP` 为 roboRIO IP；回到官方赛场 Radio 时改回 `0.0.0.0`。
