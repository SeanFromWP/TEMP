package util;

/**
 * The Subsystem abstract class, which serves as a basic framework for all robot subsystems. Each subsystem outputs
 * commands to SmartDashboard, has a stop routine (for after each match), and a routine to zero all sensors, which helps
 * with calibration.
 * <p>
 * All Subsystems only have one instance (after all, one robot does not have two drivetrains), and functions get the
 * instance of the drivetrain and act accordingly. Subsystems are also a state machine with a desired state and actual
 * state; the robot code will try to match the two states with actions. Each Subsystem also is responsible for
 * instantializing all member components at the start of the match.
 */

public interface GammaSubsystem {
    /** 初始化，即歸零所有布林值以及動作 */
    public abstract void initializeSubsystem();

    /** 歸零所有布林值 */
    public abstract void refreshSubsystem();

    /** 歸位所有動作 */
    public abstract void resetSubsystem();
    
    /** 停止所有動作 */
    public abstract void stopSubsystem();

    public abstract void periodic();

    public abstract void updateLog();

    /** 確認有沒有重設完成 */
    public abstract boolean isSubsystemRefreshed();
}