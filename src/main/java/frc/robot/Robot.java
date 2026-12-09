// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.SignalLogger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.commands.StowArmCommand.StowArmCommand;
import frc.robot.subsystems.vision.Vision;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * 机器人主入口（基于 AdvantageKit LoggedRobot）。
 *
 * 负责初始化日志通道与 RobotContainer，并在每个控制周期内先刷新视觉位姿融合、再运行 CommandScheduler。
 */
public class Robot extends LoggedRobot {
  private Command m_autonomousCommand;
  private final RobotContainer m_robotContainer;

  public Robot() {
    // 禁用 Phoenix 6 Hoot 自动写盘，避免 roboRIO 2 未插 U 盘时向内部闪存 /home/lvuser/logs 持续写文件；
    // 统一使用 AdvantageKit WPILOGWriter（自动检测 U 盘 /U/logs）与 NT4 实时回传。
    SignalLogger.enableAutoLogging(false);
    Logger.recordMetadata("ProjectName", "10711_20259993_learning");

    Logger.addDataReceiver(new WPILOGWriter());
    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();

    m_robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // 顺序不可颠倒：先刷新视觉融合与最新目标帧，再运行 CommandScheduler，避免对准命令消费上一帧旧数据。
    Vision.mInstance.update(m_robotContainer.drivetrain);
    CommandScheduler.getInstance().run();

    Logger.recordOutput("RobotPose", m_robotContainer.drivetrain.getState().Pose);
    Logger.recordOutput("Driver/LeftTriggerAxis", m_robotContainer.controller.getLeftTriggerAxis());
    Logger.recordOutput(
        "Driver/RightTriggerAxis", m_robotContainer.controller.getRightTriggerAxis());
  }

  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();
    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void teleopInit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
    // 切入遥控时通过安全收臂状态机分步归位（先缩 Extension，再抬 Pivot 离地后收 Wrist），
    // 避免贴地或伸臂态 Disable 重启时顶地或带长臂翻转。
    CommandScheduler.getInstance().schedule(new StowArmCommand());
  }

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }
}
