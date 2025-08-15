package team10034.frc2025;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import team10034.frc2025.subsystems.Drive.SwerveSubsystem;
import team10034.frc2025.subsystems.Slide.SlideSubsystem;
import util.GammaMath;

public class RobotContainer {
    private final SwerveSubsystem swerveSubsystem = new SwerveSubsystem();
    private final SlideSubsystem slideSubsystem = new SlideSubsystem();
   // private final VisionSubsystem visionSubsystem = new VisionSubsystem(swerveSubsystem);
    private static XboxController joystick;
    private boolean isFieldOriented;
    private boolean leftForXY;
    private Timer timer;

    public RobotContainer() {
        joystick = new XboxController(0);
        isFieldOriented = true;
        leftForXY = true;
        timer = new Timer();

        //autoAlignCommand = new AutoAlignCommand(swerveSubsystem, visionSubsystem);
    }

    public void containerInit(){
        timer.reset();
        timer.start();
    }
    
    public void containerAuto(){
        if (timer.get() < 2){
            swerveSubsystem.JoystickToChassisSpeeds(0, -0.15, 0);
        } else {
            swerveSubsystem.JoystickToChassisSpeeds(0, 0, 0);
        }
    }

    public void containerPeriodic() {
        driverPeriodic();
    }

    private void driverPeriodic(){
        extraBindings();
        driveBindings();
        controlBindings();
    }

    private void driveBindings() {
        slideSubsystem.resetSubsystem();
        double x, y, rot;
        if (leftForXY) {
            y = -joystick.getLeftY();
            x = joystick.getLeftX();
            rot = -joystick.getRightX();
        } else {
            y = -joystick.getRightY();
            x = joystick.getRightX();
            rot = -joystick.getLeftX();
        }

        x = GammaMath.floatPow(x, 1.7);
        y = GammaMath.floatPow(y, 1.7);
        rot = GammaMath.floatPow(rot, 4) * 5;
        if (Math.abs(rot) <= 0.05){
            rot = 0;
        }

        swerveSubsystem.JoystickToChassisSpeeds(x, y, rot);
    }
    
    private void extraBindings(){
        if (joystick.getYButton()){
            swerveSubsystem.resetGyro();
        }

        if (joystick.getPOV() == 0){
            addSpd();
        } else if (joystick.getPOV() == 180){
            minusSpd();
        }
    }

    private void addSpd(){
        Constants.SpeedConstants.Voltage.kFrontShootVoltage[3] += 0.1;
        Constants.SpeedConstants.Voltage.kBackShootVoltage[3] += 0.1;
    }

    private void minusSpd(){
        Constants.SpeedConstants.Voltage.kFrontShootVoltage[3] -= 0.09;
        Constants.SpeedConstants.Voltage.kBackShootVoltage[3] -= 0.09;
    }

    private void controlBindings(){
        //GRIPPER
        if (joystick.getAButton()) {
            slideSubsystem.shootL1();
        } else if (joystick.getBButton()) {
            slideSubsystem.shootL4();
        } 

        if (joystick.getRightBumperButton()) {
            slideSubsystem.trigger();
            slideSubsystem.intake();
        }

        if (joystick.getLeftBumperButton()) {
            slideSubsystem.stopShoot();
        }
    }
}