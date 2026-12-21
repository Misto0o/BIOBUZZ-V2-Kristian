package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.GateLogic.GateCommand;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.IntakeTransferController;
import org.firstinspires.ftc.teamcode.Utils.RobotLogic.RobotMode;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.Gate;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;
import org.junit.Test;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * 12/2026 gate / transfer wrappers: they only take the controller's interlocked Output, the gate's
 * closed position is 0.0 (team, servos zeroed 12/16) and its open position is still unset, and a
 * missing gate or transfer motor never throws. Fake devices (Proxy) on a PC; no robot values.
 */
public class GateTransferApplyTest {

    private final List<String> calls = new ArrayList<>();

    @SuppressWarnings("unchecked")
    private <T> T fake(Class<T> type, String label) {
        InvocationHandler h = (proxy, m, args) -> {
            if (m.getName().equals("toString")) return label;
            if (m.getName().equals("hashCode")) return System.identityHashCode(proxy);
            if (m.getName().equals("equals")) return proxy == args[0];
            calls.add(label + "." + m.getName() + (args == null ? "()" : Arrays.toString(args)));
            Class<?> r = m.getReturnType();
            if (r == boolean.class) return false;
            if (r == int.class) return 0;
            if (r == long.class) return 0L;
            if (r == double.class) return 0.0;
            if (r == float.class) return 0f;
            return null;
        };
        return (T) Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[] { type }, h);
    }

    /** Same contract as HardwareMap.get(), without the Android device info a PC can't load. */
    private static final class FakeHardwareMap extends HardwareMap {
        private final Map<String, Object> devices = new HashMap<>();

        FakeHardwareMap() { super(null, null); }

        void add(String name, Object device) { devices.put(name, device); }

        @Override
        public <T> T get(Class<? extends T> type, String name) {
            Object d = devices.get(name);
            if (d == null || !type.isInstance(d)) {
                throw new IllegalArgumentException("Unable to find a hardware device with name \"" + name + "\"");
            }
            return type.cast(d);
        }
    }

    /** A controller output from a real controller (Output has no public constructor). */
    private static IntakeTransferController.Output output(RobotMode mode, boolean fire, boolean gateConfigured) {
        IntakeTransferController.Config c = new IntakeTransferController.Config();
        c.transferFullPower = 0.9;
        c.transferLowPower = 0.2;
        IntakeTransferController itc = new IntakeTransferController(c);
        IntakeTransferController.Inputs in = new IntakeTransferController.Inputs();
        in.mode = mode;
        in.fireOverride = fire;
        in.gateConfigured = gateConfigured;
        return itc.update(in);
    }

    @Test
    public void closedIsZeroAndOpenIsStillUnset() {
        assertEquals(0.0, Gate.CLOSED_POS, 0.0);
        assertTrue(Double.isNaN(Gate.OPEN_POS));
        assertTrue(Double.isNaN(TransferMotor.INTAKE_TRANSFER_POWER));
    }

    @Test
    public void gateHoldsClosedAtZeroAndNeverOpensWhileOpenIsUnset() {
        FakeHardwareMap map = new FakeHardwareMap();
        map.add(Gate.NAME, fake(Servo.class, "gate"));
        Gate.INSTANCE.init(map);
        assertTrue("init sends nothing (G403): " + calls, calls.isEmpty());
        assertTrue(Gate.INSTANCE.canClose());
        assertFalse("OPEN_POS unset: cannot open", Gate.INSTANCE.isConfigured());

        Gate.INSTANCE.apply(output(RobotMode.INTAKE, false, false));
        assertEquals(Arrays.asList("gate.setPosition[0.0]"), calls);
        assertEquals(GateCommand.CLOSED, Gate.INSTANCE.getLastCommand());

        calls.clear();
        // Even a firing output cannot open it: the controller saw gateConfigured = false.
        IntakeTransferController.Output fire = output(RobotMode.SHOOT, true, Gate.INSTANCE.isConfigured());
        assertEquals(GateCommand.CLOSED, fire.gate);
        Gate.INSTANCE.apply(fire);
        assertTrue("closed already sent, nothing new: " + calls, calls.isEmpty());
    }

    @Test
    public void missingGateForgetsTheOldServoAndApplyDoesNothing() {
        FakeHardwareMap good = new FakeHardwareMap();
        good.add(Gate.NAME, fake(Servo.class, "oldGate"));
        Gate.INSTANCE.init(good);
        try {
            Gate.INSTANCE.init(new FakeHardwareMap()); // gate missing: init throws, V2TeleOp catches it
            throw new AssertionError("init should throw for a missing servo");
        } catch (IllegalArgumentException expected) {
            // ok
        }
        calls.clear();
        Gate.INSTANCE.apply(output(RobotMode.INTAKE, false, false));
        assertTrue("the previous OpMode's servo must not be commanded: " + calls, calls.isEmpty());
        assertFalse(Gate.INSTANCE.canClose());
        assertNull(Gate.INSTANCE.getLastCommand());
    }

    @Test
    public void transferSendsTheInterlockedPower() {
        FakeHardwareMap map = new FakeHardwareMap();
        map.add(TransferMotor.NAME, fake(DcMotor.class, "transfer"));
        TransferMotor.INSTANCE.init(map);
        calls.clear();
        IntakeTransferController.Output o = output(RobotMode.SHOOT, true, false); // gate cannot open
        TransferMotor.INSTANCE.apply(o);
        assertEquals(0.2, TransferMotor.INSTANCE.getLastPower(), 0.0);
        assertEquals(Arrays.asList("transfer.setPower[0.2]"), calls);
        TransferMotor.INSTANCE.apply(output(RobotMode.SHOOT, true, true));          // gate open
        assertEquals(0.9, TransferMotor.INSTANCE.getLastPower(), 0.0);
        TransferMotor.INSTANCE.stop();
        assertEquals(0.0, TransferMotor.INSTANCE.getLastPower(), 0.0);
    }

    @Test
    public void missingTransferMotorIsIgnoredAndTheGateStillWorks() {
        FakeHardwareMap map = new FakeHardwareMap();
        map.add(Gate.NAME, fake(Servo.class, "gate"));
        try {
            TransferMotor.INSTANCE.init(map); // transfer missing: init throws, as V2TeleOp catches
            throw new AssertionError("init should throw for a missing motor");
        } catch (IllegalArgumentException expected) {
            // ok
        }
        TransferMotor.INSTANCE.apply(output(RobotMode.SHOOT, true, true)); // nothing to command, no throw
        assertEquals(0.0, TransferMotor.INSTANCE.getLastPower(), 0.0);
        Gate.INSTANCE.init(map);
        calls.clear();
        Gate.INSTANCE.apply(output(RobotMode.INTAKE, false, false));
        assertEquals(Arrays.asList("gate.setPosition[0.0]"), calls);
    }

    @Test
    public void wrappersHaveNoPublicWayAroundTheController() throws Exception {
        for (Method m : TransferMotor.class.getDeclaredMethods()) {
            if (!Modifier.isPublic(m.getModifiers()) || Modifier.isStatic(m.getModifiers())) continue;
            assertFalse("public TransferMotor." + m.getName() + " would bypass the interlock",
                    m.getName().equals("setDir") || m.getName().equals("setPower") || m.getName().equals("send"));
        }
        for (Method m : Gate.class.getDeclaredMethods()) {
            if (!Modifier.isPublic(m.getModifiers()) || Modifier.isStatic(m.getModifiers())) continue;
            assertFalse("public Gate." + m.getName() + " would bypass the interlock", m.getName().equals("command"));
        }
        assertNull(Gate.class.getMethod("apply", IntakeTransferController.Output.class).getAnnotation(Deprecated.class));
    }
}
