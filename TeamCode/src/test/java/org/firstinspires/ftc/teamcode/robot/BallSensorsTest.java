package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Utils.RobotLogic.BringUpLogic;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeLogic.BallCounter;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.BallSensors;
import org.firstinspires.ftc.teamcode.robot.Intake.IntakeHardware.BallSensors.Pin0Channel;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Proxy;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.HashMap;
import java.util.Map;

/**
 * Ball-count rework: IntakeHardware.BallSensors (digital channels) with fake DigitalChannels
 * (java.lang.reflect.Proxy) on a PC, plus SOURCE-TEXT checks that the runtime path never reads the
 * exit sensors over I2C and that the setup OpMode writes only on a button press.
 * Nothing here proves anything about the real sensors.
 */
public class BallSensorsTest {

    /** A fake channel: getState() returns pinHigh[0]; failRead makes it throw. */
    private static final class Pin {
        boolean high;
        boolean failRead;
        DigitalChannel.Mode mode = null;
        int reads;
    }

    private static DigitalChannel fake(Pin p, String info) {
        InvocationHandler h = (proxy, m, args) -> {
            switch (m.getName()) {
                case "toString": return "fakeDigital";
                case "hashCode": return System.identityHashCode(proxy);
                case "equals": return proxy == args[0];
                case "getState":
                    if (p.failRead) throw new RuntimeException("read failed (fake)");
                    p.reads++;
                    return p.high;
                case "setMode":
                    if (args[0] instanceof DigitalChannel.Mode) p.mode = (DigitalChannel.Mode) args[0];
                    return null;
                case "getConnectionInfo": return info;
                default:
                    Class<?> r = m.getReturnType();
                    if (r == boolean.class) return false;
                    if (r == int.class) return 0;
                    return null;
            }
        };
        return (DigitalChannel) Proxy.newProxyInstance(DigitalChannel.class.getClassLoader(),
                new Class<?>[]{DigitalChannel.class}, h);
    }

    private static final class FakeHardwareMap extends HardwareMap {
        private final Map<String, Object> devices = new HashMap<>();

        FakeHardwareMap() { super(null, null); }

        @Override
        public <T> T get(Class<? extends T> type, String name) {
            Object d = devices.get(name);
            if (d == null || !type.isInstance(d)) {
                throw new IllegalArgumentException("Unable to find a hardware device with name \"" + name + "\"");
            }
            return type.cast(d);
        }
    }

    @Test
    public void namesAndDefaults() {
        assertEquals("entryBeam", BallSensors.ENTRY_NAME);
        assertEquals(4, BallSensors.EXIT_COUNT);
        for (int i = 0; i < 4; i++) assertEquals("exitSensor" + (i + 1), BallSensors.EXIT_NAMES[i]);
        assertTrue("Pololu 5460 is active-low", BallSensors.ENTRY_ACTIVE_LOW);
        assertEquals(Pin0Channel.UNVERIFIED, BallSensors.EXIT_PIN0_CHANNEL);
        // Every counting time is UNVERIFIED: NaN until tuned.
        assertTrue(Double.isNaN(BallSensors.ENTRY_DEBOUNCE_SEC));
        assertTrue(Double.isNaN(BallSensors.ENTRY_MIN_CLEAR_SEC));
        assertTrue(Double.isNaN(BallSensors.ENTRY_STUCK_SEC));
        assertTrue(Double.isNaN(BallSensors.EXIT_DEBOUNCE_SEC));
        assertTrue(Double.isNaN(BallSensors.EXIT_MERGE_WINDOW_SEC));
        assertTrue(Double.isNaN(BallSensors.DRIFT_FIX_SEC));
        BallCounter c = new BallCounter(BallSensors.counterConfig());
        assertFalse("robot defaults: counting unavailable until tuned", c.isEntryConfigured());
        assertFalse(c.isExitConfigured());
    }

    @Test
    public void allMissingNeverThrowsAndIsUnavailable() {
        BallSensors b = BallSensors.INSTANCE;
        b.init(new FakeHardwareMap());
        b.update();
        BallCounter.Readings r = new BallCounter.Readings();
        r.entryAvailable = true;
        r.exitAvailable[2] = true;
        b.fill(r);
        assertFalse(r.entryAvailable);
        for (int i = 0; i < 4; i++) assertFalse(r.exitAvailable[i]);
        assertFalse(b.isEntryPresent());
        assertEquals(0, b.exitsFound());
        assertFalse(b.getEntryError().isEmpty());
    }

    @Test
    public void entryIsActiveLowAndExitsAreSkippedIndividually() {
        FakeHardwareMap map = new FakeHardwareMap();
        Pin entry = new Pin(), exit2 = new Pin();
        map.devices.put("entryBeam", fake(entry, "hub; digital port 0"));
        map.devices.put("exitSensor2", fake(exit2, "hub; digital port 3"));
        BallSensors b = BallSensors.INSTANCE;
        b.init(map);
        assertEquals("INPUT mode set", DigitalChannel.Mode.INPUT, entry.mode);
        assertEquals(DigitalChannel.Mode.INPUT, exit2.mode);
        assertEquals(1, b.exitsFound());

        BallCounter.Readings r = new BallCounter.Readings();
        entry.high = true;
        exit2.high = BallSensors.EXIT_ACTIVE_LOW; // "no ball" level
        b.update();
        b.fill(r);
        assertTrue(r.entryAvailable);
        assertFalse("pin high = clear", r.entryBlocked);
        assertFalse(r.exitAvailable[0]);
        assertTrue(r.exitAvailable[1]);
        assertFalse(r.exitSeen[1]);

        entry.high = false;
        exit2.high = !BallSensors.EXIT_ACTIVE_LOW; // "ball" level
        b.update();
        b.fill(r);
        assertTrue("pin low = object within 5 cm", r.entryBlocked);
        assertTrue(r.exitSeen[1]);
        assertEquals("one digital read per present device per update", 2, entry.reads);
    }

    @Test
    public void aFailingReadMarksTheDeviceMissingWithoutThrowing() {
        FakeHardwareMap map = new FakeHardwareMap();
        Pin entry = new Pin();
        map.devices.put("entryBeam", fake(entry, "x"));
        BallSensors b = BallSensors.INSTANCE;
        b.init(map);
        entry.failRead = true;
        b.update();
        assertFalse(b.isEntryPresent());
        assertTrue(b.getEntryError().startsWith("read failed"));
        BallCounter.Readings r = new BallCounter.Readings();
        b.fill(r);
        assertFalse(r.entryAvailable);
    }

    @Test
    public void pin0ChannelCheck() {
        assertEquals(1, BringUpLogic.digitalChannel("Control Hub Portal; Control Hub; digital port 1"));
        assertEquals(6, BringUpLogic.digitalChannel("x; digital port 6"));
        assertEquals(-1, BringUpLogic.digitalChannel("x; analog port 1"));
        assertEquals(-1, BringUpLogic.digitalChannel(null));
        assertEquals("channel unknown", BallSensors.pin0ChannelCheck("?", Pin0Channel.ODD));
        assertTrue(BallSensors.pin0ChannelCheck("x; digital port 3", Pin0Channel.UNVERIFIED).contains("UNVERIFIED"));
        assertTrue(BallSensors.pin0ChannelCheck("x; digital port 3", Pin0Channel.ODD).contains("= Pin 0"));
        assertTrue(BallSensors.pin0ChannelCheck("x; digital port 3", Pin0Channel.EVEN).contains("NOT Pin 0"));
        assertTrue(BallSensors.pin0ChannelCheck("x; digital port 2", Pin0Channel.EVEN).contains("= Pin 0"));
    }

    @Test
    public void badIndexThrows() {
        try {
            BallSensors.INSTANCE.isExitPresent(4);
            fail();
        } catch (IllegalArgumentException expected) { /* ok */ }
    }

    // ── Source-text checks ──

    private static final String PKG = "src/main/java/org/firstinspires/ftc/teamcode/";

    private static String source(String rel) throws IOException {
        File f = new File(PKG + rel);                 // Gradle runs unit tests from the TeamCode folder
        if (!f.exists()) f = new File("TeamCode/" + PKG + rel);
        if (!f.exists()) fail("Cannot find " + rel + " (working dir " + new File(".").getAbsolutePath() + ")");
        return new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
    }

    /** Code only: drops // and block comments so documentation may mention I2C. */
    private static String code(String s) {
        return s.replaceAll("(?s)/\\*.*?\\*/", "").replaceAll("//[^\\n]*", "");
    }

    private static final String[] I2C_READS = {
            "RevColorSensorV3", "ColorRangefinder", "I2cDeviceSynch", "readDistance", "getDistance",
            "getNormalizedColors"
    };

    private static void assertNoI2c(String rel, String code) {
        for (String bad : I2C_READS) {
            assertFalse(rel + " runtime path must not use " + bad + " (exit sensors are read as digital channels)",
                    code.contains(bad));
        }
    }

    @Test
    public void runtimePathHasNoI2cReadForBallSensors() throws IOException {
        String hw = code(source("robot/Intake.java"));
        int start = hw.indexOf("class BallSensors");
        assertTrue(start >= 0);
        String ballSensors = hw.substring(start);
        assertNoI2c("IntakeHardware.BallSensors", ballSensors);
        assertTrue(ballSensors.contains("DigitalChannel.class"));
        assertTrue(ballSensors.contains("getState()"));
        assertNoI2c("teleop/V2TeleOp", code(source("teleop/V2TeleOp.java")));
        assertNoI2c("tuning/V2BallSensorTuning", code(source("tuning/V2BallSensorTuning.java")));
        assertNoI2c("Utils/IntakeLogic", code(source("robot/Intake.java")));
    }

    @Test
    public void tuningOpModesDriveNoMechanisms() throws IOException {
        for (String rel : new String[]{"tuning/V2BallSensorTuning.java", "tuning/V2ExitSensorSetup.java"}) {
            String c = code(source(rel));
            for (String bad : new String[]{"DcMotor", "CRServo", "hardware.Servo", "Drivetrain", "Intake.INSTANCE",
                    "TransferMotor", "Gate.INSTANCE", "setPower", "setPosition"}) {
                assertFalse(rel + " must drive no mechanism (" + bad + ")", c.contains(bad));
            }
        }
    }

    @Test
    public void exitSetupWritesOnlyOnAButtonPress() throws IOException {
        String raw = source("tuning/V2ExitSensorSetup.java");
        assertTrue("credit link kept", raw.contains("https://docs.brushlandlabs.com"));
        assertTrue(raw.contains("@TeleOp(name = \"Tune: V2 Exit Sensor Setup\", group = \"Tuning\")"));
        String c = code(raw);
        assertTrue("threshold defaults to NaN", c.contains("public static double PIN0_MAX_DISTANCE_MM = Double.NaN;"));
        assertTrue(c.contains("if (Double.isNaN(maxMm)) return \"REFUSED"));
        String op = c.substring(0, c.indexOf("class ColorRangefinder"));
        // The only call that writes is write(...), and it is only reached from the Cross press edge.
        assertEquals("setPin0Digital called once, inside write()", 1, count(op, ".setPin0Digital("));
        assertEquals(0, count(op, ".setPin1"));
        assertEquals(0, count(op, ".setPin0Analog("));
        assertEquals(0, count(op, ".setLedBrightness("));
        assertEquals(0, count(op, ".setI2cAddress("));
        assertEquals(0, count(op, ".setPin0InvertHue("));
        assertEquals(1, count(op, "lastWrite = write("));
        int press = op.indexOf("if (cross && !lastCross) {");
        int call = op.indexOf("lastWrite = write(");
        assertTrue("write only inside the Cross press edge", press >= 0 && call > press && call - press < 200);
        assertTrue("prints what was written", op.contains("getLastWrite()"));
    }

    private static int count(String s, String what) {
        int n = 0;
        for (int i = s.indexOf(what); i >= 0; i = s.indexOf(what, i + 1)) n++;
        return n;
    }
}
