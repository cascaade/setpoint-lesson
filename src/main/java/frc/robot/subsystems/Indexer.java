package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.Constants.IndexerConstants.INDEXER_MOTOR_CAN_ID;
import static frc.robot.Constants.IndexerConstants.INDEXER_MOTOR_CONFIG;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class Indexer extends SubsystemBase {
    private final SparkMax indexerMotor = new SparkMax(INDEXER_MOTOR_CAN_ID, MotorType.kBrushless);
    private final RelativeEncoder indexerEncoder = indexerMotor.getEncoder();
    private final SparkClosedLoopController indexerController = indexerMotor.getClosedLoopController();

    private final IndexerIOInputsAutoLogged inputs = new IndexerIOInputsAutoLogged();
    private final LoggedNetworkNumber setpoint = new LoggedNetworkNumber("/Indexer/Setpoint", 0.0);

    private final LoggedNetworkNumber kP = new LoggedNetworkNumber("/Indexer/kP", 0.0);
    private final LoggedNetworkNumber kI = new LoggedNetworkNumber("/Indexer/kI", 0.0);
    private final LoggedNetworkNumber kD = new LoggedNetworkNumber("/Indexer/kD", 0.0);

    private double lastKP = kP.get();
    private double lastKI = kI.get();
    private double lastKD = kD.get();

    public Indexer() {
        indexerMotor.configure(
            INDEXER_MOTOR_CONFIG,
            ResetMode.kNoResetSafeParameters,
            PersistMode.kPersistParameters
        );
    }

    public Command runGoToSetpoint() {
        return run(() -> {
            indexerController.setSetpoint(setpoint.get(), ControlType.kPosition, ClosedLoopSlot.kSlot0);
        });
    }

    public Command runStop() {
        return run(() -> {
            indexerMotor.setVoltage(0);
        });
    }

    @Override
    public void periodic() {
        double currentP = kP.get();
        double currentI = kI.get();
        double currentD = kD.get();

        if (currentP != lastKP || currentI != lastKI || currentD != lastKD) {
            SparkMaxConfig pidConfig = new SparkMaxConfig();
            pidConfig.closedLoop.pid(currentP, currentI, currentD);
            indexerMotor.configure(
                pidConfig,
                ResetMode.kNoResetSafeParameters,
                PersistMode.kNoPersistParameters
            );

            lastKP = currentP;
            lastKI = currentI;
            lastKD = currentD;
        }

        inputs.distance.mut_replace(indexerEncoder.getPosition(), Meters);
        inputs.appliedVolts.mut_replace(indexerMotor.getAppliedOutput() * indexerMotor.getBusVoltage(), Volts);
        inputs.current.mut_replace(indexerMotor.getOutputCurrent(), Amps);

        Logger.processInputs("Indexer", inputs);
    }
}
