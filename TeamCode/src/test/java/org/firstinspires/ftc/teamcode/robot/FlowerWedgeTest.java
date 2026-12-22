package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.hardware.ServoImpl;

import org.firstinspires.ftc.teamcode.robot.FlowerWedge.WedgeLogic.Status;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge.WedgeLogic.WedgeState;
import org.junit.After;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.FlowerWedge;

import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

// Tests the pure helpers and the position constants, plus (Run 5) the raw value each servo receives,
// through FlowerWedge.init / command and the SDK's real ServoImpl on a fake controller (no robot).
public class FlowerWedgeTest {

    /**
     * RAW setPosition values measured on the robot 12/20 with a bare test OpMode, both servos FORWARD.
     * These are the measurement record; the constants in FlowerWedge are logical values derived from
     * them, and the test checks the real path turns the constants back into these.
     */
    private static final double RAW_LEFT_UP = 0.200, RAW_LEFT_DOWN = 0.700;
    private static final double RAW_RIGHT_UP = 0.600, RAW_RIGHT_DOWN = 0.100;
    /**
     * 1 - 0.9 is 0.09999999999999998 in double arithmetic (not the double nearest 0.1), so compare
     * within 1e-12: far below any servo's resolution (about 1e-3).
     */
    private static final double EPS = 1e-12;

    /** Run 5: the subject changed on purpose (was placeholderPositionsAreUnset: all NaN). */
    @Test
    public void measuredPositionsAreSet() {
        assertTrue(FlowerWedge.positionsSet());
        assertEquals(Status.OK, FlowerWedge.outputFor(WedgeState.UP).status);
        assertEquals(Status.OK, FlowerWedge.outputFor(WedgeState.DOWN).status);
        assertEquals(Status.NO_COMMAND_YET, FlowerWedge.outputFor(WedgeState.UNKNOWN).status);
    }

    @Test
    public void notConfiguredBeforeInit() {
        assertFalse(FlowerWedge.INSTANCE.isPresent());
        assertFalse(FlowerWedge.INSTANCE.isConfigured());
        assertTrue(Double.isNaN(FlowerWedge.INSTANCE.getLastLeft()));
    }

    @Test
    public void setPositionsWithoutServosDoesNothing() {
        FlowerWedge.INSTANCE.setPositions(0.3, 0.7);   // no servos: must not throw, nothing recorded
        assertTrue(Double.isNaN(FlowerWedge.INSTANCE.getLastLeft()));
        assertTrue(Double.isNaN(FlowerWedge.INSTANCE.getLastRight()));
        FlowerWedge.INSTANCE.command(null);
    }

    @Test
    public void directionsAreMirrored() {
        assertNotNull(FlowerWedge.LEFT_DIRECTION);
        assertNotEquals(FlowerWedge.LEFT_DIRECTION, FlowerWedge.RIGHT_DIRECTION);
    }

    @Test
    public void firstPressStateIsAPosition() {
        assertNotEquals(WedgeState.UNKNOWN, FlowerWedge.FIRST_PRESS_STATE);
        assertNotNull(FlowerWedge.FIRST_PRESS_STATE);
    }

    @Test
    public void namesAreDistinct() {
        assertNotEquals(FlowerWedge.LEFT_NAME, FlowerWedge.RIGHT_NAME);
    }

    // ── Run 5: raw values through the real path ──────────────────────────────────

    /**
     * FlowerWedge.init (sets LEFT_DIRECTION / RIGHT_DIRECTION) -> FlowerWedge.outputFor(state) -> command ->
     * setPositions -> ServoImpl.setPosition (SDK: REVERSE sends 1 - position) -> the controller.
     * Nothing is sent in init (G403) or for UNKNOWN.
     */
    @Test
    public void upAndDownSendTheMeasuredRawValues() {
        Map<Integer, Double> raw = new HashMap<>();
        ServoController ctrl = recordingController(raw);
        FakeHardwareMap map = new FakeHardwareMap();
        map.add(FlowerWedge.LEFT_NAME, new ServoImpl(ctrl, 0));
        map.add(FlowerWedge.RIGHT_NAME, new ServoImpl(ctrl, 1));

        FlowerWedge.INSTANCE.init(map);
        assertTrue(FlowerWedge.INSTANCE.isConfigured());
        assertTrue("init sends no position (G403)", raw.isEmpty());

        FlowerWedge.INSTANCE.command(FlowerWedge.outputFor(WedgeState.UNKNOWN));
        assertTrue("UNKNOWN sends nothing", raw.isEmpty());

        FlowerWedge.INSTANCE.command(FlowerWedge.outputFor(WedgeState.UP));
        assertEquals("left UP raw", RAW_LEFT_UP, raw.get(0), EPS);
        assertEquals("right UP raw", RAW_RIGHT_UP, raw.get(1), EPS);

        FlowerWedge.INSTANCE.command(FlowerWedge.outputFor(WedgeState.DOWN));
        assertEquals("left DOWN raw", RAW_LEFT_DOWN, raw.get(0), EPS);
        assertEquals("right DOWN raw", RAW_RIGHT_DOWN, raw.get(1), EPS);

        FlowerWedge.INSTANCE.command(FlowerWedge.outputFor(WedgeState.UP));
        assertEquals("left back UP raw", RAW_LEFT_UP, raw.get(0), EPS);
        assertEquals("right back UP raw", RAW_RIGHT_UP, raw.get(1), EPS);
    }

    /** Tune: V2 Lower Body moves one side at a time. */
    @Test
    public void commandOneMovesOnlyThatSide() {
        Map<Integer, Double> raw = new HashMap<>();
        ServoController ctrl = recordingController(raw);
        FakeHardwareMap map = new FakeHardwareMap();
        map.add(FlowerWedge.LEFT_NAME, new ServoImpl(ctrl, 0));
        map.add(FlowerWedge.RIGHT_NAME, new ServoImpl(ctrl, 1));
        FlowerWedge.INSTANCE.init(map);
        FlowerWedge.INSTANCE.commandOne(true, WedgeState.UNKNOWN);
        assertTrue("UNKNOWN sends nothing", raw.isEmpty());
        FlowerWedge.INSTANCE.commandOne(true, WedgeState.DOWN);
        assertEquals(RAW_LEFT_DOWN, raw.get(0), EPS);
        assertFalse("right side untouched", raw.containsKey(1));
        FlowerWedge.INSTANCE.commandOne(false, WedgeState.UP);
        assertEquals(RAW_RIGHT_UP, raw.get(1), EPS);
        assertEquals(RAW_LEFT_DOWN, raw.get(0), EPS);
    }

    /** Puts the singleton back to "no servos" (init nulls its fields first, then throws on the missing name). */
    @After
    public void resetWedgeSingleton() {
        try {
            FlowerWedge.INSTANCE.init(new FakeHardwareMap());
        } catch (IllegalArgumentException expected) {
            // missing servos: fields stay null, last positions NaN
        }
    }

    /** A ServoController that records the last setServoPosition per port; every other call is a no-op. */
    private static ServoController recordingController(Map<Integer, Double> raw) {
        return (ServoController) Proxy.newProxyInstance(ServoController.class.getClassLoader(),
                new Class<?>[] { ServoController.class }, (proxy, m, args) -> {
                    if (m.getName().equals("setServoPosition")) raw.put((Integer) args[0], (Double) args[1]);
                    if (m.getName().equals("hashCode")) return System.identityHashCode(proxy);
                    if (m.getName().equals("equals")) return proxy == args[0];
                    if (m.getName().equals("toString")) return "fakeServoController";
                    Class<?> r = m.getReturnType();
                    if (r == boolean.class) return false;
                    if (r == int.class) return 0;
                    if (r == double.class) return 0.0;
                    return null;
                });
    }

    /**
     * The SDK's HardwareMap.get() reads Android device info, which can't load on a PC, so get() is
     * overridden with the same contract (as in SingletonInitResetTest).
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
}
