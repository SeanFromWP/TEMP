package team10034.frc2025;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.geometry.Translation2d;

public final class Constants {
    public static final class RobotConstants {
            public static final class Measurements {
                public static final double kWheelbaseWidth = 0.485;
                public static final double kWheelbaseDiagonal = kWheelbaseWidth * Math.pow(2,0.5);
                public static final double kWheelDiameter = 0.1016;
                public static final double kGearRatio = 6.75;
                public static final double kWheelCircumference = Math.PI * kWheelDiameter;
            }
            public static final class Limits {
                public static final int kMaxRPM = 5676;
                
                public static final double kMaxMetersPerSecond = 0.1016 * Math.PI * kMaxRPM / 60 / Measurements.kGearRatio;
                public static final double kMaxModuleMetersPerSecond = 4; // M/S TODO
            }
            public static final class Hardware {
                public static final double kNeoTicksPerRound = 42;
                public static final double kEncoderResolution = 4096;
            }
    }

    public static final class SubsystemConstants {
        public static final class Swerve {
        public static final Translation2d rFModuleOffset = new Translation2d(RobotConstants.Measurements.kWheelbaseWidth / 2.0, RobotConstants.Measurements.kWheelbaseWidth / 2.0);
        public static final Translation2d rBModuleOffset = new Translation2d(RobotConstants.Measurements.kWheelbaseWidth / 2.0, -RobotConstants.Measurements.kWheelbaseWidth / 2.0);
        public static final Translation2d lFModuleOffset = new Translation2d(-RobotConstants.Measurements.kWheelbaseWidth / 2.0, RobotConstants.Measurements.kWheelbaseWidth / 2.0);
        public static final Translation2d lBModuleOffset = new Translation2d(-RobotConstants.Measurements.kWheelbaseWidth / 2.0, -RobotConstants.Measurements.kWheelbaseWidth / 2.0);

        public static final PIDConstants translationConstants = new PIDConstants(0.0, 0, 0);
        public static final PIDConstants rotationConstants = new PIDConstants(0.0, 0.0, 0.0);
    }
}

    public static final class DeadbandConstants {
        // 控制器 Deadband
        public static final double kSteerControllerDeadband = 0.09;
        public static final double kDriveControllerDeadband = 0.09;

        // 應用 Deadband
        public static final double kSteerApplyingDeadband = 0.5;
        public static final double kDriveApplyingDeadband = 0.09;
    }

    public static final class PortConstants {
        public static final class CAN {

            // Drive motor ports
            public static final int kLeftFrontDriveMotorPort = 31;
            public static final int kRightFrontDriveMotorPort = 32;
            public static final int kLeftBackDriveMotorPort = 33;
            public static final int kRightBackDriveMotorPort = 34;

            // Steer motor ports
            public static final int kLeftFrontSteerMotorPort = 21;
            public static final int kRightFrontSteerMotorPort = 22;
            public static final int kLeftBackSteerMotorPort = 23;
            public static final int kRightBackSteerMotorPort = 24;

            // Steer encoder ports
            public static final int kLeftFrontSteerEncoderPort = 11;
            public static final int kRightFrontSteerEncoderPort = 12;
            public static final int kLeftBackSteerEncoderPort = 13;
            public static final int kRightBackSteerEncoderPort = 14;

            // Gyro port
            public static final int kGyroPort = 60;

            public static final int kTriggerMotorPort = 35;
            public static final int kFrontShooterMotorPort = 36;
            public static final int kBackShooterMotorPort = 37;


        }
    }

    public static class ConvertUtil {
        public static double RPMToMetersPerSecond(double velocity){
            return velocity / RobotConstants.Limits.kMaxRPM * RobotConstants.Limits.kMaxMetersPerSecond;
        }

        public static double RPMToRadiansPerSecond(double velocity) {
            return RPMToMetersPerSecond(velocity) / (RobotConstants.Measurements.kWheelbaseDiagonal / 2);
        }

        public static double MetersPerSecondToRPM(double metersPerSecond){
            return metersPerSecond / RobotConstants.Limits.kMaxMetersPerSecond * RobotConstants.Limits.kMaxRPM;
        }
    }

    public static final class SpeedConstants {
        public static final class Voltage {
            public static double[] kFrontShootVoltage = {2.2 , 4.038, 4.038, 4.038, -2}; // TODO
            public static double[] kBackShootVoltage = {2.2, 4.0445, 4.0445, 4.0445, -2}; // TODO

            public static final double kTriggerVoltage = -2.5;
        }
        public static final double kWheelSpd = 0.3;
    }

    public static final class RatioConstants {
        public static double kSlideCMPerEncoder(double cm) {
            return cm * (RobotConstants.Hardware.kEncoderResolution / 16) / Math.PI;
        }
    }
}