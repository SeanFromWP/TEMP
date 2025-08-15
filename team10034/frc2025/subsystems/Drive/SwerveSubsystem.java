package team10034.frc2025.subsystems.Drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
//import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

/*
import util.Elastic; // ElasticLib
import util.Elastic.Notification.NotificationLevel;
*/
import com.ctre.phoenix6.hardware.Pigeon2;

import team10034.frc2025.Constants.ConvertUtil;
import team10034.frc2025.Constants.RobotConstants;
import team10034.frc2025.Constants.SubsystemConstants;
import util.GammaMath;

/**
 * Basic simulation of a swerve subsystem with the methods needed by PathPlanner
*/
public class SwerveSubsystem extends SubsystemBase {
  private final SwerveModule[] modules;
  private final SwerveModule lF, rF, lB, rB;
  private final SwerveDriveKinematics kinematics;
  private final SwerveDriveOdometry odometry;
  private Pigeon2 gyro;
  private PIDController rotationController;
  private Rotation2d cachedGyroRotation = new Rotation2d();
  private final ChassisSpeeds cachedSpeeds;
  private double offset;

  public SwerveSubsystem() {
    gyro = new Pigeon2(60);
    gyro.reset();
    lF = new SwerveModule(21, 11, 8, 31);
    rF = new SwerveModule(22, 12, 83, 32);
    lB = new SwerveModule(23, 13, 108-90, 33);
    rB = new SwerveModule(24, 14, 121-90, 34);
    modules = new SwerveModule[]{lF, rF, lB, rB};
    kinematics = new SwerveDriveKinematics(
      SubsystemConstants.Swerve.lFModuleOffset, 
      SubsystemConstants.Swerve.rFModuleOffset, 
      SubsystemConstants.Swerve.lBModuleOffset, 
      SubsystemConstants.Swerve.rBModuleOffset
    );
    odometry = new SwerveDriveOdometry(kinematics, gyro.getRotation2d(), getPositions());
    cachedSpeeds = new ChassisSpeeds(0, 0, 0);

    try{
      RobotConfig config = RobotConfig.fromGUISettings();

      // Configure AutoBuilder  
      AutoBuilder.configure(
        this::getPose, 
        this::resetPose, 
        this::getSpeeds, 
        this::driveRobotRelative, 
        new PPHolonomicDriveController(
          SubsystemConstants.Swerve.translationConstants,
          SubsystemConstants.Swerve.rotationConstants
        ),
        config,
        () -> {
            var alliance = DriverStation.getAlliance();
            if (alliance.isPresent()) {
                return alliance.get() == DriverStation.Alliance.Blue; //TODO
            }
            return false;
        },
        this
      );
    } catch(Exception e){
      DriverStation.reportError("Failed to load PathPlanner config and configure AutoBuilder", e.getStackTrace());
    } 
    rotationController = new PIDController(0.03, 0.006, 0.001);
    //SmartDashboard.putNumber("Target Angle", 0);
}

  @Override
  public void periodic() {
    odometry.update(getGyroRotation2d(), getPositions());
    //SmartDashboard.putNumber("Current Angle", getGyroRotation2d().getDegrees());
    //SmartDashboard.putString("Odometry", odometry.getPoseMeters().toString());
    //double target = SmartDashboard.getNumber("Target Angle", 0);
    //moveToAngle(Rotation2d.fromDegrees(target));
  }

  public Rotation2d getGyroRotation2d() {
    // 獲取原始陀螺儀數據
    double rawYaw = gyro.getYaw().getValueAsDouble(); // / 14151 * 14400;
    
    // 檢查聯盟狀態
    var alliance = DriverStation.getAlliance();
    boolean isBlueAlliance = alliance.isPresent() && alliance.get() == DriverStation.Alliance.Blue;
    
    // 根據聯盟調整角度
    double adjustedYaw;
    if (isBlueAlliance) {
        // 藍方：原始角度
        adjustedYaw = rawYaw;
    } else {
        // 紅方：反轉並加180度
        adjustedYaw = rawYaw + 180;
    }
    
    cachedGyroRotation = Rotation2d.fromDegrees(adjustedYaw);
    return cachedGyroRotation;
}

  public Pose2d getPose() {
    return odometry.getPoseMeters();
  }
  public void resetGyro() {
    gyro.reset();
  }

  public void resetPose(Pose2d pose) {
    System.out.println(pose);
    odometry.resetPosition(getGyroRotation2d(), getPositions(), pose);
  }

  public ChassisSpeeds getSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  public void driveFieldRelative(ChassisSpeeds speeds) {
    ChassisSpeeds fieldRelativeSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
        speeds.vxMetersPerSecond, 
        speeds.vyMetersPerSecond, 
        speeds.omegaRadiansPerSecond, 
        getGyroRotation2d()
    );
    setModuleStates(fieldRelativeSpeeds);
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    setModuleStates(speeds);
  }

  public void setModuleStates(ChassisSpeeds speeds) {
    SwerveModuleState[] states = kinematics.toSwerveModuleStates(speeds);
    setStates(states);
  }

  public void setStates(SwerveModuleState[] targetStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, RobotConstants.Limits.kMaxModuleMetersPerSecond);

    for (int i = 0; i < modules.length; i++) {
      modules[i].setTargetState(targetStates[i]);
    }
  }

  public SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[modules.length];
    for (int i = 0; i < modules.length; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  public SwerveModulePosition[] getPositions() {
    //SmartDashboard.putString("LF", lF.getState().toString());
    //SmartDashboard.putString("RF", rF.getState().toString());
    //SmartDashboard.putString("LB", lB.getState().toString());
    //SmartDashboard.putString("RB", rB.getState().toString());
    return new SwerveModulePosition[] {lF.getPosition(), rF.getPosition(), lB.getPosition(), rB.getPosition()};
  }

  public void moveToAngle(Rotation2d targetAngle) {

    Rotation2d currentAngle = getGyroRotation2d();

    // 計算最短角度誤差
    double error = targetAngle.minus(currentAngle).getDegrees() % 360;
    if (error > 180){
      error = error - 360;
    }

    //SmartDashboard.putNumber("Error", error);
    //SmartDashboard.putNumber("Speed", 0);
    //SmartDashboard.putNumber("Current Angle", currentAngle.getDegrees());
    //SmartDashboard.putNumber("Target Angle", targetAngle.getDegrees());

    // 誤差小於 3° 則停止
    if (Math.abs(error) < 4) {
        driveRobotRelative(new ChassisSpeeds(0, 0, 0));
        return;
    }

    rotationController.setP(0.04 - ((180 - (Math.abs(error))) / 180 * 0.025));
    rotationController.setI(0.03 - 0.003 * (180 - (Math.abs(error))) / 180);
    double output = rotationController.calculate(0, error);
    output = MathUtil.clamp(output, -3.0, 3.0); // 限制輸出範圍

    //SmartDashboard.putNumber("Output", output);
    driveRobotRelative(new ChassisSpeeds(0, 0, output));
  }

  public void JoystickToChassisSpeeds(double x, double y, double rot) {
    double moveAngle;
    moveAngle = Math.toDegrees(Math.atan2(y, x));

    if (Math.abs(x) < 0.04) x = 0;
    if (Math.abs(y) < 0.04) y = 0;
    if (Math.abs(rot) < 0.04) rot = 0;

    double speed = ConvertUtil.RPMToMetersPerSecond(Math.hypot(x, y) * RobotConstants.Limits.kMaxRPM);

    //SmartDashboard.putNumber("Rot", rot);
    //SmartDashboard.putNumber("offset", offset);

    double robotOffset = true ? 0 : getGyroRotation2d().getDegrees();
    double cosA = Math.cos(Math.toRadians(robotOffset));
    double sinA = Math.sin(Math.toRadians(robotOffset));
    double rotatedX = speed * Math.cos(Math.toRadians(moveAngle)) * cosA - speed * Math.sin(Math.toRadians(moveAngle)) * sinA;
    double rotatedY = speed * Math.cos(Math.toRadians(moveAngle)) * sinA + speed * Math.sin(Math.toRadians(moveAngle)) * cosA;
    moveAngle = Math.toDegrees(Math.atan2(rotatedY, rotatedX ));
    speed = Math.hypot(rotatedX, rotatedY);

    // 這裡避免 new，直接修改物件的內容

    cachedSpeeds.vxMetersPerSecond = rotatedX;
    cachedSpeeds.vyMetersPerSecond = rotatedY;
    cachedSpeeds.omegaRadiansPerSecond = rot;
    driveFieldRelative(cachedSpeeds);
  }
}