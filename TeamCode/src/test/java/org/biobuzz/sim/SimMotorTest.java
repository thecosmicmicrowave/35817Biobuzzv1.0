package org.biobuzz.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.shooter.Flywheel;
import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.junit.Test;

/** SimMotor: the SDK's own DcMotorImplEx over a fake hub, which is what NextMotor casts its device to. */
public class SimMotorTest {

    private static final double EPS = 1e-12;

    @Test
    public void encoderVelocityReadsBackThroughTheSdkDirection() {
        SimMotor motor = new SimMotor();
        motor.setEncoderVelocity(2300);
        assertEquals(2300, motor.getVelocity(), EPS);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        assertEquals(-2300, motor.getVelocity(), EPS);
    }

    @Test
    public void flywheelSpunTheShootingWayReadsPositiveRpmFromMotor1() {
        BiobuzzSim sim = new BiobuzzSim();
        DcMotorEx motor1 = sim.hardwareMap.get(DcMotorEx.class, Flywheel.MOTOR_1);
        motor1.setPower(Flywheel.MOTOR_1_REVERSED ? -1.0 : 1.0);
        for (int i = 0; i < 100; i++) {
            sim.step(0.02);
        }
        double rpm = motor1.getVelocity() / Flywheel.COUNTS_PER_REV * 60.0 * (Flywheel.ENCODER_REVERSED ? -1 : 1);
        assertTrue("model " + sim.flywheelRpm() + " RPM", sim.flywheelRpm() > 3000);
        assertEquals(sim.flywheelRpm(), rpm, 1e-6);
    }

    @Test
    public void powerReachesTheHub() {
        SimMotor motor = new SimMotor();
        motor.setPower(0.6);
        assertEquals(0.6, motor.hubPower(), EPS);
        motor.setPower(-0.25);
        assertEquals(-0.25, motor.hubPower(), EPS);
    }

    @Test
    public void reverseDirectionFlipsWhatTheHubIsSent() {
        SimMotor motor = new SimMotor();
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        motor.setPower(0.6);
        assertEquals(-0.6, motor.hubPower(), EPS);
        assertEquals(0.6, motor.getPower(), EPS);
    }

    @Test
    public void zeroPowerBehaviorReachesTheHub() {
        SimMotor motor = new SimMotor();
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        assertEquals(DcMotor.ZeroPowerBehavior.BRAKE, motor.hubZeroPowerBehavior());
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, motor.getZeroPowerBehavior());
    }

    @Test
    public void currentAndModeCallsDoNotThrow() {
        SimMotor motor = new SimMotor();
        assertEquals(0.0, motor.getCurrent(CurrentUnit.AMPS), 0.0);
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor.getMode());
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, motor.getMode());
        assertEquals("SimMotor", motor.getDeviceName());
        assertTrue(motor.getConnectionInfo().contains("sim"));
    }

    @Test
    public void foundByNameAsTheTypesOurCodeAsksFor() {
        SimMotor motor = new SimMotor();
        FakeHardwareMap hardwareMap = new FakeHardwareMap();
        hardwareMap.register("flywheel", motor);
        assertSame(motor, (DcMotorImplEx) hardwareMap.get("flywheel"));
        assertSame(motor, hardwareMap.get(DcMotorEx.class, "flywheel"));
        assertSame(motor, hardwareMap.dcMotor.get("flywheel"));
    }

    @Test
    public void callsTheSimDoesNotModelThrowWithTheirName() {
        SimMotor motor = new SimMotor();
        try {
            motor.getCurrentPosition();
            fail("the encoder count is not simulated");
        } catch (UnsupportedOperationException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("getMotorCurrentPosition"));
        }
        try {
            motor.setVelocity(100);
            fail("hub velocity control is not simulated");
        } catch (UnsupportedOperationException e) {
            assertTrue(e.getMessage(), e.getMessage().contains("setMotorVelocity"));
        }
    }
}
