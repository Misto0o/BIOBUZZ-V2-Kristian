package org.firstinspires.ftc.teamcode.Utils;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;

import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Utils.Leds.LedStatus;
import org.junit.Test;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;
import org.firstinspires.ftc.teamcode.Utils.Leds.PrismLeds;

/**
 * PrismLeds with the real vendor driver on a fake I2C client (java.lang.reflect.Proxy), on a PC.
 * Checks: missing device never throws, sends only on change, I2C errors never throw.
 * Nothing here proves anything about the real device.
 */
public class PrismLedsTest {

    private int writes = 0;
    private boolean failWrites = false;

    private I2cDeviceSynchSimple fakeClient() {
        InvocationHandler h = (proxy, m, args) -> {
            switch (m.getName()) {
                case "toString": return "fakePrismClient";
                case "hashCode": return System.identityHashCode(proxy);
                case "equals": return proxy == args[0];
                case "write":
                    if (failWrites) throw new RuntimeException("I2C write failed (fake)");
                    writes++;
                    return null;
                case "read":
                    byte[] b = new byte[(Integer) args[1]];
                    b[0] = 24;
                    return b;
                default:
                    Class<?> r = m.getReturnType();
                    if (r == boolean.class) return false;
                    if (r == int.class) return 0;
                    return null;
            }
        };
        return (I2cDeviceSynchSimple) Proxy.newProxyInstance(I2cDeviceSynchSimple.class.getClassLoader(),
                new Class<?>[]{I2cDeviceSynchSimple.class}, h);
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

    private PrismLeds withDevice() {
        FakeHardwareMap map = new FakeHardwareMap();
        map.devices.put(PrismLeds.NAME, new GoBildaPrismDriver(fakeClient(), false));
        PrismLeds leds = new PrismLeds();
        leds.init(map);
        return leds;
    }

    private static final LedStatus.State INTAKE2 =
            new LedStatus.State(LedStatus.Look.INTAKE, 0.5, LedStatus.Pattern.STEADY, "INTAKE 2/4");
    private static final LedStatus.State FAULT =
            new LedStatus.State(LedStatus.Look.FAULT, 1, LedStatus.Pattern.SLOW_BLINK, "FAULT");

    @Test
    public void missingDeviceIsNotConfiguredAndNeverThrows() {
        PrismLeds leds = new PrismLeds();
        leds.init(new FakeHardwareMap());
        assertEquals(PrismLeds.Status.NOT_CONFIGURED, leds.getStatus());
        assertFalse(leds.isConfigured());
        assertFalse(leds.show(INTAKE2));
        leds.off();
        leds.off();
        assertEquals(0, leds.getSendCount());
        assertTrue(leds.describe().startsWith("not configured"));
    }

    @Test
    public void readsDeviceLedCountOnce() {
        PrismLeds leds = withDevice();
        assertEquals(PrismLeds.Status.READY, leds.getStatus());
        assertEquals(24, leds.getDeviceLedCount());
    }

    @Test
    public void sendsOnlyOnChange() {
        PrismLeds leds = withDevice();
        assertTrue(leds.show(INTAKE2));
        int afterFirst = writes;
        assertTrue("a send writes to the device", afterFirst > 0);
        for (int k = 0; k < 50; k++) assertFalse(leds.show(INTAKE2));
        assertFalse("equal state (other reason text) is not re-sent",
                leds.show(new LedStatus.State(LedStatus.Look.INTAKE, 0.5, LedStatus.Pattern.STEADY, "other")));
        assertEquals(afterFirst, writes);
        assertTrue(leds.show(FAULT));
        assertTrue(writes > afterFirst);
        assertEquals(2, leds.getSendCount());
    }

    @Test
    public void offClearsOnceThenNothing() {
        PrismLeds leds = withDevice();
        leds.show(FAULT);
        int w = writes;
        leds.off();
        assertTrue(writes > w);
        int w2 = writes;
        leds.off();
        assertEquals(w2, writes);
        assertEquals(LedStatus.OFF, leds.getLastSent());
    }

    @Test
    public void i2cErrorNeverThrowsAndIsNotRetriedForSameState() {
        PrismLeds leds = withDevice();
        failWrites = true;
        assertTrue(leds.show(INTAKE2));
        assertEquals(PrismLeds.Status.ERROR, leds.getStatus());
        assertFalse(leds.isLastSendOk());
        assertFalse("same state not retried every loop", leds.show(INTAKE2));
        failWrites = false;
        assertTrue(leds.show(FAULT));
        assertEquals(PrismLeds.Status.READY, leds.getStatus());
        assertTrue(leds.isLastSendOk());
    }

    @Test
    public void brightnessIsCapped() {
        PrismLeds leds = withDevice();
        leds.setBrightness(1000);
        assertEquals(PrismLeds.BRIGHTNESS, leds.getBrightness());
        leds.setBrightness(-5);
        assertEquals(0, leds.getBrightness());
    }

    @Test
    public void everyLookHasAColourAndOffIsBlack() {
        for (LedStatus.Look l : LedStatus.Look.values()) {
            assertTrue(l.toString(), PrismLeds.colourOf(l) != null);
        }
        assertEquals(0, PrismLeds.colourOf(LedStatus.Look.OFF).red + PrismLeds.colourOf(LedStatus.Look.OFF).green
                + PrismLeds.colourOf(LedStatus.Look.OFF).blue);
    }
}
