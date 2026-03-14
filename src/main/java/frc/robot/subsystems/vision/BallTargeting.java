package frc.robot.subsystems.vision;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.vision.VisionIO.BallObservation;

public class BallTargeting {
    private static BallTargeting instance;
    public static BallTargeting getInstance() {
        if (instance == null) instance = new BallTargeting();
        return instance;
    }
    private BallTargeting() {}

    private static final boolean INVERT_CORRECTION = false; // flip to true if robot goes wrong way

    // private static final double MIN_CONFIDENCE = 0.50; // limelight can do this but here anyways just in case

    private static final double CLUSTER_CONE_DEG = 15.0; // balls within this angle count as a cluster

    private final org.littletonrobotics.junction.networktables.LoggedNetworkNumber tuningKP = new org.littletonrobotics.junction.networktables.LoggedNetworkNumber("BallTargeting/kP", 0.04);

    // PID on tx — output is a lateral (Y) chassis speed correction in m/s
    // Tune kP first. kI and kD start at 0.
    private final PIDController lateralPID = new PIDController(0.04, 0.0, 0.0);

    private BallObservation bestBall = null;

    // Normalized robot speed supplier (0 to 1), set by RobotContainer
    private java.util.function.DoubleSupplier normalizedSpeedSupplier = () -> 0.0;

    public void setNormalizedSpeedSupplier(java.util.function.DoubleSupplier supplier) {
        this.normalizedSpeedSupplier = supplier;
    }

    public void update(VisionIOInputsAutoLogged[] inputs, int cameraIndex) {
        if (inputs == null || cameraIndex >= inputs.length) {
            bestBall = null;
            lateralPID.reset();
            publishToNT();
            return;
        }
        bestBall = selectBestBall(inputs[cameraIndex].ballObservations);
        if (bestBall == null) {
            lateralPID.reset();
        }
        publishToNT();
    }

    private BallObservation selectBestBall(BallObservation[] detections) {
        if (detections == null || detections.length == 0) return null;

        List<BallObservation> valid = new ArrayList<>(detections.length);
        for (BallObservation obs : detections) valid.add(obs);
        if (valid.isEmpty()) return null;
        if (valid.size() == 1) return valid.get(0);

        double bestScore = -1;
        BallObservation best = null;
        for (BallObservation candidate : valid) {
            double score = 0;
            for (BallObservation other : valid) {
                if (Math.abs(candidate.tx() - other.tx()) <= CLUSTER_CONE_DEG) {
                    score += other.area();
                }
            }
            if (score > bestScore) {
                bestScore = score;
                best = candidate;
            }
        }
        return best;
    }

    public boolean hasBall() {
        return bestBall != null;
    }

    public BallObservation getBestBall() {
        return bestBall;
    }

    public double getTxDegrees() {
        return bestBall != null ? bestBall.tx() : 0.0;
    }


    /**
     * Returns lateral chassis speed correction in m/s (robot-relative Y axis).
     * Scaled by normalized robot speed so correction increases as robot moves faster.
     * Feed this directly into SwerveDrive as a Y translation override.
     * 
     * Positive = shift right, Negative = shift left (verify sign on robot).
     */
    public double getLateralCorrection() {
        if (bestBall == null) return 0.0;
            double normalizedSpeed = normalizedSpeedSupplier.getAsDouble();
            lateralPID.setP(tuningKP.getAsDouble());
            double pidOutput = lateralPID.calculate(bestBall.tx(), 0.0);
            double correction = pidOutput * normalizedSpeed;
        return INVERT_CORRECTION ? -correction : correction;
    }

    private void publishToNT() {
        org.littletonrobotics.junction.Logger.recordOutput("BallTargeting/HasBall", hasBall());
        org.littletonrobotics.junction.Logger.recordOutput("BallTargeting/TxDegrees", getTxDegrees());
        org.littletonrobotics.junction.Logger.recordOutput("BallTargeting/Area", bestBall != null ? bestBall.area() : 0.0);
        org.littletonrobotics.junction.Logger.recordOutput("BallTargeting/Confidence", bestBall != null ? bestBall.confidence() : 0.0);
        org.littletonrobotics.junction.Logger.recordOutput("BallTargeting/LateralCorrection", getLateralCorrection());
        org.littletonrobotics.junction.Logger.recordOutput("BallTargeting/NormalizedSpeed", normalizedSpeedSupplier.getAsDouble());
    }
}