# tuning/

> **TUNING ONLY.** OpModes for measuring and tuning values on the robot. They
> are not match code. This is the **only** place new V2 code uses FTC
> Dashboard (robot classes and match OpModes use plain telemetry).

| OpMode (Driver Station name) | Class | Status |
|---|---|---|
| **Tune: V2 Ball Sensors** (group `Tuning`) | `V2BallSensorTuning` | Compiles; **NOT verified on hardware.** |

---

## V2BallSensorTuning

Adapted from the old robot's `Utils/SensorColor`, without the Spindexer
dependency or the purple/green color ranges. Use it to choose
`BallSensors.SENSOR1_THRESHOLD_IN`, `SENSOR2_THRESHOLD_IN` and `GAIN` (see
[`robot/README.md`](../robot/README.md)).

**Moves nothing.** It gets only the four color sensors (names from
`BallSensors.NAMES`: entry A/B, top A/B), each in its own try/catch, so a
missing sensor shows `not configured (...)` and the others still work.
Readings start during init.

**Shown for each sensor:** distance (inches; the SDK reports 0.25–6.0, and 6.0
when it sees nothing), raw hue / saturation / value and gain.

**Shown for each position (entry pair, top pair):** the combined distance for
both `ANY` and `ALL` with the combiner status, whether the current position
threshold would call it "present" (or `threshold unset`), which mode the robot
uses (`BallSensors.COMBINE_MODE`), the captured empty and ball min/max, and a
suggested threshold. Also the loop time in ms, to see what the 4 sensor reads
cost (**check it on the robot**; each sensor needs its own I2C bus, see
`robot/README.md`).

### Controls (gamepad 1)

| Control | Action |
|---|---|
| Left bumper | Select entry sensor A / B for the gain buttons |
| Right bumper | Select top sensor A / B for the gain buttons |
| Cross / Triangle | Selected entry sensor gain +0.1 / −0.1 per press (never below 1) |
| Circle / Square | Selected top sensor gain +0.1 / −0.1 per press (never below 1) |
| Hold Dpad up / down | Capture entry pair **empty** / **ball** readings (both sensors) |
| Hold Dpad left / right | Capture top pair **empty** / **ball** readings (both sensors) |
| Options | Clear all captures |

The gain starts at whatever the sensor reports (`getGain()`); it isn't set by
the code until you press a gain button. The old robot used gain 2 (reference
only). Gain changes last only while this OpMode runs.

### How to pick a threshold
1. Configure all four sensors on the robot as **REV Color Sensor V3** with the
   names above (or change the names in `BallSensors`).
2. Run **Tune: V2 Ball Sensors**. Adjust the gain if needed.
3. With **no ball** at the intake entry, hold **Dpad up** for a few seconds.
   Move a ball around where it really passes and hold **Dpad down**. Both
   entry sensors are captured together (invalid readings skipped), because
   they share one threshold. Repeat for the top pair with Dpad left / right.
4. If it shows a **suggested threshold** (the midpoint between the largest
   ball reading and the smallest empty reading), copy it into
   `BallSensors.SENSORx_THRESHOLD_IN` and the gain into `BallSensors.GAIN`.
   If it shows **OVERLAP**, distance alone can't tell empty from ball at that
   spot: move the sensor or try another gain.
5. Re-check with the real balls, lighting and robot. The suggestion is a
   starting point only (**UNVERIFIED**).

The suggestion math is `Utils/ThresholdCapture` (unit-tested).
