package team10034.frc2025.subsystems.Drive;

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import team10034.frc2025.Constants.RobotConstants;
import team10034.frc2025.Constants.ConvertUtil;

public class SwerveModule {
    private final SparkMax steerMotor;
    private final SparkMax driveMotor;
    private final CANcoder canCoder;
    private final RelativeEncoder driveEncoder;

    private final PIDController steerPIDController;
    private final PIDController drivePIDController;
    private final SimpleMotorFeedforward driveFeedforward;

    private final SwerveModuleState moduleState = new SwerveModuleState();

    private double lastPosition = 0.0;
    private double totalDistance = 0.0;

    private final double offset;
    private final double tolerance = 1.0;
    private final double driveDeadband = 0;
    private double currentTargetAngle = 0;
    private double currentTargetRPM = 0;

    private double cachedAbsoluteAngle = 0.0;
    private SwerveModulePosition position = new SwerveModulePosition();

    // Drive feedforward constants 
    private static final double kS_drive = 0.2;  // Volts
    private static final double kV_drive = 2.3;    // Volts * seconds / meter
    private static final double kA_drive = 0.0;    // Volts * seconds^2 / meter

    // Steering feedforward constants
    private static final double kS_steer = 0.18;  // Volts for static friction
    private static final double kV_steer = 1;  // Volts per degree/second (optional)

    private double lastTargetVelocity = 0.0; // For drive acceleration calculation
    private double lastTime = 0.0;           // For dr  ive time delta

    public SwerveModule(int steerMotorID, int canCoderID, double offset, int driveMotorID) {
        this.steerMotor = new SparkMax(steerMotorID, SparkMax.MotorType.kBrushless);
        this.driveMotor = new SparkMax(driveMotorID, SparkMax.MotorType.kBrushless);
        this.canCoder = new CANcoder(canCoderID);
        this.driveEncoder = driveMotor.getEncoder();
        driveEncoder.setPosition(0);

        this.offset = offset;
        this.steerPIDController = new PIDController(0.0053, 0.0, 0.0);
        this.drivePIDController = new PIDController(0.000072, 0, 0.000004);
        this.driveFeedforward = new SimpleMotorFeedforward(kS_drive, kV_drive, kA_drive);
        position = new SwerveModulePosition();

        lastTime = System.currentTimeMillis() / 1000.0; // Initialize time in seconds
    }

    public SwerveModuleState getState() {
        moduleState.speedMetersPerSecond = getMetersPerSecond();
        moduleState.angle = Rotation2d.fromDegrees(getAbsoluteAngle());
        return moduleState;
    }

    public SwerveModulePosition getPosition() {
        cachedAbsoluteAngle = getAbsoluteAngle();
        double adjustedAngle = cachedAbsoluteAngle;
        if (getSpeed() < 0) {
            adjustedAngle += 180;
        }
        position = new SwerveModulePosition(totalDistance, Rotation2d.fromDegrees(adjustedAngle));
        return position;
    }

    public void setTargetState(SwerveModuleState targetState) {
        SwerveModuleState optimizedState = SwerveModuleState.optimize(targetState, Rotation2d.fromDegrees(getAbsoluteAngle()));
        currentTargetAngle = optimizedState.angle.getDegrees();
        currentTargetRPM = ConvertUtil.MetersPerSecondToRPM(optimizedState.speedMetersPerSecond);
        updateSteering();
        updateDriving();
        updatePosition();
    }

    private double getAbsoluteAngle() {
        return positionToDegrees(canCoder.getPosition().getValueAsDouble(), offset);
    }
    
    private double getMetersPerSecond() {
        return ConvertUtil.RPMToMetersPerSecond(driveEncoder.getVelocity());
    }
    
    private double getSpeed() {
        return driveEncoder.getVelocity();
    }

    private void updatePosition() {
        double currentPosition = driveEncoder.getPosition();
        double deltaPosition = currentPosition - lastPosition;
        double distanceMoved = Math.abs(deltaPosition * RobotConstants.Measurements.kWheelCircumference) / RobotConstants.Measurements.kGearRatio;
        
        totalDistance += distanceMoved;
        lastPosition = currentPosition;
    }

    private void updateSteering() {
        double angleError = Math.IEEEremainder(currentTargetAngle - cachedAbsoluteAngle, 360); 
        if (Math.abs(angleError) > 90) {
            angleError -= Math.copySign(180, angleError);
            currentTargetRPM *= -1;
        }
    
        if (Math.abs(angleError) < tolerance) {
            steerMotor.set(0.0);
        } else {
            // Calculate PID output (already in -1 to 1 range)
            double pidOutput = steerPIDController.calculate(angleError);
            
            // Calculate feedforward for steering
            double feedforwardVoltage = Math.copySign(kS_steer, angleError); // Static friction component
            double feedforwardOutput = feedforwardVoltage / 12.0; // Convert to -1 to 1 range
            
            // Optional velocity feedforward
            // Combine PID and feedforward
            double totalOutput = pidOutput + feedforwardOutput;

            // Clamp to valid motor output range
            steerMotor.set(MathUtil.clamp(totalOutput, -1.0, 1.0));
        }
    }

    private void updateDriving() {
        double rpmFactor = Math.abs(currentTargetRPM) / RobotConstants.Limits.kMaxRPM;
    
        // Calculate feedforward
        double currentTime = System.currentTimeMillis() / 1000.0; // Time in seconds
        double deltaTime = currentTime - lastTime;
        double targetVelocityMPS = ConvertUtil.RPMToMetersPerSecond(currentTargetRPM);
        double acceleration = (targetVelocityMPS - lastTargetVelocity) / (deltaTime > 0 ? deltaTime : 0.02); // Default to 20ms if no time change
        double feedforwardVoltage = driveFeedforward.calculate(targetVelocityMPS, acceleration);

        // Convert feedforward voltage to control output (-1 to 1), assuming 12V system
        double feedforwardOutput = feedforwardVoltage / 12.0;
        
        // Calculate PID output (already in -1 to 1 range based on your tuning)
        double pidOutput = drivePIDController.calculate(driveEncoder.getVelocity(), currentTargetRPM);
    
        // Combine PID and feedforward
        double totalOutput = pidOutput + feedforwardOutput;
        driveMotor.set(MathUtil.clamp(Math.abs(totalOutput) < driveDeadband ? 0.0 : totalOutput, -1.0, 1.0));
    
        // Update last values for next iteration    
        lastTargetVelocity = targetVelocityMPS;
        lastTime = currentTime;
    }

    private double positionToDegrees(double position, double offsetAngle) {
        double angle = (position * 360.0) - offsetAngle;
        return ((angle % 360) + 360) % 360;
    }
}