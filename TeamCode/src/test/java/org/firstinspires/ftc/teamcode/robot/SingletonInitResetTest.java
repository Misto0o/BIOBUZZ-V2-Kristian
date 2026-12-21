package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.TransferMotor;
import org.firstinspires.ftc.teamcode.robot.TurretSystem.TurretHardware.TurretServos;
import org.junit.Test;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Review R12 (REVIEW_REPORT.md, Run 3). The singletons TransferMotor and TurretServos must not keep
 * the PREVIOUS OpMode's hardware objects when init() throws part-way (a device missing from the new
 * configuration). Gate, Wedge and Flywheel already null their fields first.
 *
 * Uses a HardwareMap subclass and fake devices (java.lang.reflect.Proxy) on a PC. Device names
 * come from the classes' own constants; nothing here is a robot value.
 */
public class SingletonInitResetTest {

    /** Records every method called on the fake devices. */
    private final List<String> calls = new ArrayList<>();

    @SuppressWarnings("unchecked")
    private <T> T fake(Class<T> type, String label) {
        InvocationHandler h = (proxy, m, args) -> {
            if (m.getName().equals("toString")) return label;
            if (m.getName().equals("hashCode")) return System.identityHashCode(proxy);
            if (m.getName().equals("equals")) return proxy == args[0];
            calls.add(label + "." + m.getName());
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

    /**
     * The SDK's HardwareMap.get() reads Android device info (com.qualcomm.robotcore.util.Device),
     * which can't load on a PC, so get() is overridden with the same contract: the device with that
     * name and type, else IllegalArgumentException.
     */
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

    private static FakeHardwareMap map() {
        return new FakeHardwareMap();
    }

    @Test
    public void transferMotorForgetsTheOldMotorWhenInitThrows() {
        FakeHardwareMap good = map();
        good.add(TransferMotor.NAME, fake(DcMotor.class, "oldTransfer"));
        TransferMotor.INSTANCE.init(good);

        try {
            TransferMotor.INSTANCE.init(map()); // "transfer" missing in the new configuration
            fail("init() should throw for a missing motor");
        } catch (IllegalArgumentException expected) {
            // HardwareMap.get() throws for a missing name
        }
        calls.clear();
        TransferMotor.INSTANCE.setDir(1);
        TransferMotor.INSTANCE.stop();
        assertEquals("the previous OpMode's motor must not be commanded: " + calls, 0, calls.size());
        assertEquals(0.0, TransferMotor.INSTANCE.getLastPower(), 0.0);
    }

    @Test
    public void turretServosForgetTheOldLoopWhenInitThrows() {
        FakeHardwareMap good = map();
        for (String n : TurretServos.SERVO_NAMES) good.add(n, fake(CRServo.class, "old_" + n));
        good.add(TurretServos.ENCODER_NAME, new AnalogInput(fake(AnalogInputController.class, "oldEncoder"), 0));
        TurretServos.INSTANCE.init(good);
        assertNotNull("sanity: a good init builds a loop", TurretServos.INSTANCE.getGuardStatus());

        FakeHardwareMap partial = map(); // first servo present, the rest and the encoder missing
        partial.add(TurretServos.SERVO_NAMES[0], fake(CRServo.class, "new_" + TurretServos.SERVO_NAMES[0]));
        try {
            TurretServos.INSTANCE.init(partial);
            fail("init() should throw for a missing servo");
        } catch (IllegalArgumentException expected) {
            // HardwareMap.get() throws for a missing name
        }
        calls.clear();
        TurretServos.INSTANCE.periodic();
        TurretServos.INSTANCE.stop();
        assertEquals("the previous OpMode's servos / encoder must not be used: " + calls, 0, calls.size());
        assertNull("no loop after a failed init", TurretServos.INSTANCE.getGuardStatus());
        assertFalse(TurretServos.INSTANCE.isHomed());
        assertEquals(0.0, TurretServos.INSTANCE.getLastPower(), 0.0);
    }
}
