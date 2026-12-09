# 10711_20259993_learning

基于 `2026pracitise_9993-main` 的硬件配置与 `2026Rebuilt-Offseason-main` 的单 Command 状态机规范搭建的 FRC 2026 学习与验证工程，部署队号配置为 `10711`。完整保留了原车的底盘、全部机构与传感器参数以及吸球/视觉融合功能，并在单个 Command 内部用显式状态机实现了完整的 Coral 放置与吸取控制。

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
- `subsystems/vision/`、`commands/AutoScoreCoralCommand/` 与 `commands/StowArmCommand/`：
  - `Vision` + `VisionConstants`：标准 Limelight **MegaTag2 全场定位**子系统（配套 `2025 Reefscape AndyMark .fmap`）。仅在 **Disabled 静止**（同时校验轮速与 Pigeon2 世界 Z 角速度）时，用同一连续窗口内 3 帧低模糊度（`<= 0.20`、单 Tag 距 `<= 1.80 m`）MegaTag1 自动调用 `drivetrain.resetPose(...)` 对齐地图；当 Disabled 静止偏差超过 `0.25 m` 或 `5.0°` 自动重锚，同时支持 Disabled 下按 `Back` 键一键按物理正对 Tag 7 精确校准航向（并记录 `Vision/MegaTag1Pose`、`Vision/MT1MinusOdomYawDeg` 等诊断日志）；任何 Enabled 周期均拒绝 MT1 硬重置；若 Disabled 检测到搬架大偏差但 3 帧未攒满即启用，会通过 `reseedPending` 阻止旧位姿自动锁定；对齐后每周期写入 Pigeon2 全局航向（`NoFlush` + 单次 `Flush`，IMU Mode 1），对每帧 MegaTag2 仅处理一次并结合曝光帧龄、运动速度与 `samplePoseAt` 历史航向/XY 一致性过滤后，按距离动态查表标准差（`DISTANCE_TO_XY_STD_DEV`，多 Tag 自动加权、航向锁死给陀螺仪）融合进底盘里程计。
  - `AutoScoreCoralCommand` + `AutoScoreCoralCommandConstants` + `ReefTargetResolver` + `CoralTargetController`：单 Command 360° 全自动放序列状态机 `RETRACT_BEFORE_APPROACH -> WAIT_FOR_LOCALIZATION -> APPROACHING -> EJECTING -> STOW_EXTENSION -> STOW_ARM -> DONE`。`ReefTargetResolver` 在机器人开机初始化时通过 `preload()` 预加载 WPILib 内置 `2025 Reefscape AndyMark` 地图 JSON，避免首次按 `LT/RT` 卡死主循环（`PRACTICE_SINGLE_TAG_MODE = true` 仅瞄准练习架 Tag 7，上正式赛场改为 `false` 自动选最近 Reef 面）；`CoralTargetController` 支持背面选侧锁存分段绕行（先横向撤出走廊→沿外通道过面→正面贴靠）、正面带速接管法向制动包络（净空不足自动急刹/退离）、逐拍角加速度限幅及末端平滑克静摩擦底速补偿；`AutoScoreCoralCommand` 具备实时位置有效性门控、长臂退窗先缩再转、吐球脱准立停收臂、`WAIT_FOR_LOCALIZATION` 三轴安全保姿及 `PRE_STAGE` 退出撤目标等全链路安全保护。
  - `StowArmCommand`：安全收臂状态机（先停全组滚轮含 `IntakeHorizontal` 并通过 `holdRetracted` 缩回 `Extension`，低位带滞回 Brake 锁刹防 `kG` 顶出，抬 `Pivot >= 20°` 离地后收 `Wrist`；真实伸出超时禁转 `Pivot`、全部抬臂/吸球/收臂命令及 `Pivot.periodic()` 共享 `0.6 s` 堵转自动停机保护，收臂超时同步撤销未到位 `Wrist` 远方目标），供 `Robot.teleopInit()` 安全归位使用。

## 手柄按键（Xbox Controller 0）

- **左摇杆 / 右摇杆 X**：场坐标底盘平移 / 旋转
- **POV Up**：将当前车头方向设为操作手摇杆正前方（`setCurrentHeadingAsOperatorForward()`，只改摇杆视角不破坏 MegaTag2 全局 `Pose2d` 坐标系，Disabled 下可用；全自动放球期间屏蔽，联盟切换或视觉地图重锚时自动恢复联盟默认视角）
- **Back（仅 Disabled 生效）**：将车头物理正对练习室 Tag 7 摆直后按下，一键按地图精确法线反方向（`180°`）校准底盘与 Limelight 航向，绕过单 Tag MegaTag1 远距/外参航向误差，随后由 MegaTag2 自动拉准 XY 位置（可在 AdvantageScope 对比 `Vision/MT1MinusOdomYawDeg` 检验相机 Yaw 外参）
- **POV Left / POV Right**：切换全自动放序列预设档位为 **`L2` / `L3`**（默认 `L2`，Disabled 下也可切换并在 Dashboard 显示 `AutoScore/SelectedLevel`）
- **Left Trigger / Right Trigger（按住）**：`AutoScoreCoralCommand` 执行 **左支杆 / 右支杆** 360° 全自动放序列（全局位姿对准 + 航向保护并行预抬/伸展 + 到位自动吐球 + 自动安全收回；未完成首次定位、缩臂、收回或中途松手均立即交还手控底盘并安全分步收回，收回途中再次按下同侧扳机可立即重触发）
- **Left Bumper（按住）**：`IntakeInCommand` 吸取 Coral（仅在按下瞬间校验安全联锁，举高伸臂态屏蔽且不预排队延迟下砸）
- **A / X / B / Y（点按）**：启动手动点按 `ScoreCoralCommand`（`L2` / `L2_BACK` / `L3` / `L4`）并展开保持（便于原地单测三轴梯形曲线或应急手控）
- **Right Bumper（按住并松开）**：在展开状态下按住吐球，松开后自动执行 `STOW_EXTENSION -> STOW_ARM` 安全分步收回
- **方向键 下 (POV Down)**：中途取消放置并安全分步收回至 `STOW`

## 代码阅读顺序

1. `src/main/java/frc/robot/Robot.java`：生命周期入口（AdvantageKit 初始化、每周期先刷新视觉再调度命令、切遥控时安全抬臂）。
2. `src/main/java/frc/robot/RobotContainer.java`：子系统装配、手柄按键绑定与吸球安全联锁。
3. `src/main/java/frc/robot/commands/`：核心状态机命令（`AutoScoreCoralCommand`、`ScoreCoralCommand`、`IntakeInCommand`、`StowArmCommand`）及同包对准控制器 `CoralTargetController`。
4. `src/main/java/frc/robot/subsystems/`：底盘（`CommandSwerveDrivetrain`）、视觉（`vision/`）与各机械机构/传感器。

## 调参速查与部署注意

- **测试限速位置（上正式赛场前可按需恢复）**：
  - 底盘手控倍率：`RobotContainer.java` 中 `DRIVE_SPEED_SCALE`（`0.35`）、`ROTATION_SPEED_SCALE`（`0.40`）。
  - 视觉自动对准限速与 PID：`AutoScoreCoralCommandConstants.java`（第一档 1/2 速上限 `1.5 m/s`、`2.6 m/s²`、`2.2 rad/s`）。
  - 机构 Motion Magic 速度：`PivotConstants.java`（`0.15 / 0.55 / 4.0`）、`ExtensionConstants.java`（`1.05 / 3.2 / 24.0`）、`WristConstants.java`（`0.75 / 1.5 / 12.0`）。
  - 吐球电压：`IntakeConstants.java` 中 `EJECT_FORWARD_VOLTS` / `EJECT_REVERSE_VOLTS`（当前 `±5.5V`）。
  - 梯形曲线回放、日志存储与 CAN 2.0 负载管理：
    - 日志通道：已禁用 Phoenix 6 Hoot 自动写盘（`SignalLogger.enableAutoLogging(false)`），避免无 U 盘时写入 roboRIO 内部闪存；仅保留 AdvantageKit `WPILOGWriter`（U 盘 `/U/logs`）与 `NT4Publisher`。
    - 状态帧更新（设备 → roboRIO）：实车对 Swerve 底盘 13 台设备（显式保活 Pigeon2 世界 Z 轴角速度与 100 Hz 里程计帧）、机构 TalonFX 与 4 颗 CANrange 均调用 `optimizeBusUtilization(0.0)` 关闭未订阅底噪帧；闭环机构主电机订阅 `50 Hz` 位置/速度（带从电机的主电机另留 `50 Hz` 输出广播供 Follower 跟踪）、`10 Hz` 电压/电流/温度与 `10 Hz` Motion Magic 诊断帧；3 颗开环滚轮已通过 `withOpenLoopOnly()` 关闭无用 `50 Hz` 位置/速度帧；4 颗从电机以 `5 Hz` 静默刷新监控断连、温度与电流。
    - 主循环读取与控制请求重发（roboRIO → 设备）：机构与 CANrange 状态信号由 20 ms（`50 Hz`）`periodic()` 静默刷新读取（`reportError=false` 避免单帧抖动触发同步 JNI 刷屏）；Phoenix 6 机构主控请求统一设为 `50 Hz` 匹配主循环节拍，Follower 保持默认 `20 Hz` 重发，将 roboRIO CAN 2.0 负载从 `75%~100%` 压回安全区间。
- **队号与 Limelight 网络**：
  - `.wpilib/wpilib_preferences.json` 当前队号为 `10711`，若部署到其他队号车辆需同步修改。
  - 在非标准 FRC Radio 子网（如 `192.168.3.x` 练习室路由器）下，需在 Limelight Web 界面设置 `Custom NT Server IP` 为 roboRIO IP；回到官方赛场 Radio 时改回 `0.0.0.0`。
