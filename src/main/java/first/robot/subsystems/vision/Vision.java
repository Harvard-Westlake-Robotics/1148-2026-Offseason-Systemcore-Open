package first.robot.subsystems.vision;

import first.robot.RobotContainer;
import first.robot.subsystems.vision.CameraIO.TimestampedPose;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Rotation2d;

import com.limelightvision.IMUMode;

/**
 * Three Limelight 4's for vision, one on the back of the robot (shooter) and
 * one on each side
 */
public class Vision extends SubsystemBase {
    private static Vision instance;
    private CameraIOLimelight[] cameras;
    private CameraIOInputsAutoLogged[] inputs;
    private String key = "Vision";

    /**
     * When we are shooting, we only use the back limelight since it will be facing
     * the hub so will be the most accurate, and we don't want the side limelights
     * messing up the pose
     */
    @AutoLogOutput
    public boolean shootingMode = false;

    public static Vision getInstance() {
        if (instance == null) {
            instance = new Vision();
        }
        return instance;
    }

    private Vision() {
        cameras = new CameraIOLimelight[VisionConstants.limelightNames.length];
        inputs = new CameraIOInputsAutoLogged[cameras.length];
        for (int i = 0; i < cameras.length; i++) {
            cameras[i] = new CameraIOLimelight(VisionConstants.limelightNames[i]);
            inputs[i] = new CameraIOInputsAutoLogged();
        }
    }

    @Override
    public void periodic() {
        if (RobotContainer.shooterCommand.autoRotating
                || (RobotContainer.shooterCommand.autoShooting && RobotContainer.shooterCommand.runningFunnel)) {
            shootingMode = true;
        } else {
            shootingMode = false;
        }

        boolean seeingTags = false;
        for (int i = 0; i < inputs.length; i++) {
            cameras[i].updateInputs(inputs[i]);
            if (inputs[i].tagCount != 0) {
                seeingTags = true;
            }
            Logger.processInputs(key + "/" + cameras[i].getName(), inputs[i]);
        }

        Logger.recordOutput("SeeingTags", seeingTags);
    }

    public void updateElasticPose() {
        for (CameraIOLimelight camera : cameras) {
            camera.updateElasticPose();
        }
    }

    public void setUseMegaTag2(boolean useMegaTag2) {
        for (CameraIOLimelight camera : cameras) {
            camera.setUseMegaTag2(useMegaTag2);
        }
    }

    public void setThrottle(int throttle) {
        for (CameraIOLimelight camera : cameras) {
            camera.setThrottle(throttle);
        }
    }

    public void setRobotOrientation(Rotation2d yaw) {
        for (CameraIOLimelight camera : cameras) {
            camera.setRobotOrientation(yaw);
        }
    }

    public void setIMUMode(IMUMode mode) {
        for (CameraIOLimelight camera : cameras) {
            camera.setIMUMode(mode);
        }
    }

    /** Records auto/teleop with limelight rewind */
    public void recordMatch(boolean isAuto) {
        for (CameraIOLimelight camera : cameras) {
            camera.recordMatch(isAuto);
        }
    }

    // @AutoLogOutput(key = "Vision/TimestampedPoses")
    public TimestampedPose[] getTimestampedPoses() {
        TimestampedPose[] poses = new TimestampedPose[cameras.length];
        for (int i = 0; i < cameras.length; i++) {
            // Only use back limelight (index 0) when shooting
            if (shootingMode && i != 0) {
                poses[i] = null;
            } else {
                poses[i] = cameras[i].getTimestampedPose();
            }
        }
        return poses;
    }
}
