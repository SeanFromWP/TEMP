package team10034.frc2025.subsystems.Slide;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import team10034.frc2025.Constants.SpeedConstants;
import team10034.frc2025.Constants.PortConstants;
import util.GammaSubsystem;


import com.revrobotics.spark.SparkMax;

public class SlideSubsystem extends SubsystemBase implements GammaSubsystem {

    private final SparkMax frontShooter;
    private final SparkMax backShooter;
    private final SparkMax trigger;

    private Boolean lCoralCaptured = false;

    public SlideSubsystem() {
        frontShooter = new SparkMax(PortConstants.CAN.kFrontShooterMotorPort, SparkMax.MotorType.kBrushless);
        backShooter = new SparkMax(PortConstants.CAN.kBackShooterMotorPort, SparkMax.MotorType.kBrushless);
        trigger = new SparkMax(PortConstants.CAN.kTriggerMotorPort, SparkMax.MotorType.kBrushless);
        refreshSubsystem();
    }

    // ======== Overrides ========

    @Override
    public void initializeSubsystem() {
        resetSubsystem();
        refreshSubsystem();
    }

    @Override
    public void refreshSubsystem() {
        lCoralCaptured = false;
    }

    @Override
    public void resetSubsystem() {
    }

    @Override
    public void stopSubsystem() {
        frontShooter.set(0);
        backShooter.set(0);
    }

    @Override
    public void updateLog() {
    }

    @Override
    public boolean isSubsystemRefreshed() {
        return (lCoralCaptured == false);
    }

    public void stopShoot() {
        frontShooter.setVoltage(0);
        backShooter.setVoltage(0);
        trigger.setVoltage(0);
    }

    // ======== Manual Control Methods ========

    public void trigger() {
        Timer timer = new Timer();
        double DURATION = 1;
        timer.reset();
        timer.start();
        while (timer.get() <= DURATION){
            trigger.setVoltage(SpeedConstants.Voltage.kTriggerVoltage);
        }
    }

    public void shootL1() {
        frontShooter.setVoltage(SpeedConstants.Voltage.kFrontShootVoltage[0]);
        backShooter.setVoltage(SpeedConstants.Voltage.kBackShootVoltage[0]);
    }

    public void shootL4() {
        frontShooter.setVoltage(SpeedConstants.Voltage.kFrontShootVoltage[3]);
        backShooter.setVoltage(SpeedConstants.Voltage.kBackShootVoltage[3]);
    }

    public void intake() {
        frontShooter.setVoltage(SpeedConstants.Voltage.kFrontShootVoltage[4]);
        backShooter.setVoltage(SpeedConstants.Voltage.kBackShootVoltage[4]);
        trigger.setVoltage(0);
    }

    @Override
    public void periodic() {
    }
}