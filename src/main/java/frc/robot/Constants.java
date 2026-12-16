package frc.robot;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.SparkMaxConfig;

public class Constants {
    public static class IndexerConstants {
        public static final int INDEXER_MOTOR_CAN_ID = 23;

        public static final SparkMaxConfig INDEXER_MOTOR_CONFIG = new SparkMaxConfig();

        static {
            INDEXER_MOTOR_CONFIG.closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .pid(0, 0, 0)
                .outputRange(-1, 1);
            INDEXER_MOTOR_CONFIG.signals
                .primaryEncoderPositionAlwaysOn(true)
                .primaryEncoderVelocityAlwaysOn(true);
        }
    }
}
