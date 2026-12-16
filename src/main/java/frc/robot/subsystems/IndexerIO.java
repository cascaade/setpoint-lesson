package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.MutCurrent;
import edu.wpi.first.units.measure.MutDistance;
import edu.wpi.first.units.measure.MutVoltage;
import org.littletonrobotics.junction.AutoLog;

public class IndexerIO {
    @AutoLog
    public static class IndexerIOInputs {
        public MutDistance distance = Meters.mutable(0);
        public MutVoltage appliedVolts = Volts.mutable(0);
        public MutCurrent current = Amps.mutable(0);
    }
}
