package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.Constants.VisionID;

public class VisionSubsystem extends SubsystemBase{
    private static final String LIMELIGHT_NAME = VisionID.CCD_ID;

    public boolean hasTarget() {
        return LimelightHelpers.getTV(LIMELIGHT_NAME);
    }

    public double getTx() {
        return LimelightHelpers.getTX(LIMELIGHT_NAME);
    }

    public void setPipeline(int index) {
        LimelightHelpers.setPipelineIndex(LIMELIGHT_NAME, index);
    }

    @Override
    public void periodic() {}
    
}
