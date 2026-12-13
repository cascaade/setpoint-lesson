package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static frc.robot.Constants.IndexerConstants.INDEXER_MOTOR_CAN_ID;
import static frc.robot.Constants.IndexerConstants.INDEXER_MOTOR_CONFIG;

public class Indexer extends SubsystemBase {
    private final SparkMax indexerMotor = new SparkMax(INDEXER_MOTOR_CAN_ID, MotorType.kBrushless);
    private final RelativeEncoder indexerEncoder = indexerMotor.getEncoder();
    private final SparkClosedLoopController indexerController = indexerMotor.getClosedLoopController();

    private final DoubleEntry setpointEntry;
    private final DoublePublisher positionPublisher;
    private final DoublePublisher velocityPublisher;

    public Indexer() {
        NetworkTable table = NetworkTableInstance.getDefault().getTable("Indexer");
        setpointEntry = table.getDoubleTopic("Setpoint").getEntry(0);
        setpointEntry.set(0);
        positionPublisher = table.getDoubleTopic("CurrentRotations").publish();
        velocityPublisher = table.getDoubleTopic("CurrentRPM").publish();

        indexerMotor.configure(INDEXER_MOTOR_CONFIG, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
    }

    public Command runGoToSetpoint() {
        return run(() -> {
            indexerController.setSetpoint(setpointEntry.get(), ControlType.kPosition, ClosedLoopSlot.kSlot0);
        });
    }

    public Command runStop() {
        return run(() -> {
            indexerMotor.setVoltage(0);
        });
    }

    @Override
    public void periodic() {
        positionPublisher.set(indexerEncoder.getPosition());
        velocityPublisher.set(indexerEncoder.getVelocity());
    }
}
