# Vision/ — the cameras

> **Plain-English guide.** Every method, setting, risk and match rule is in
> [DETAILS.md](DETAILS.md). Read this page first.

**No camera is used in a match program yet.** Nothing here has run on the V2 robot.

---

## What is this folder?

Code for the robot's **two cameras**:

| Camera | File | What it's for |
|---|---|---|
| **Limelight 3A** | `Limelight.java` | Reads **AprilTags** (the square barcodes on the field) to work out where the robot is |
| **ThriftyCam** | `Vision.java` (`Vision.ThriftyCam`) | Looks at the floor to find **POLLEN** (the yellow balls) |

---

## Limelight (`Limelight.java`)

- **Hardware name:** `limelight`.
- **What it does:** sees AprilTags. From them it can tell which tags are visible, how
  far away a tag is, and where the robot is on the field.
- ⚠️ **It still has last season's (DECODE) values.** The tag numbers (20, 21, 22, 23, 24)
  and the field maths are from the old game. They need updating for BIOBUZZ. The team
  lead approved changing those values, but **not** the position (localization) code.
- ⚠️ If the camera isn't plugged in, it **doesn't crash**. It just acts like it sees no
  tags. If it "never sees anything", check the configuration first.
- **Protected file: ask before editing.**
- **Used by:** **Tune: V2 Drift Logger** (read-only). Config Check also checks if it is connected. Not in V2 TeleOp.
- It needs the old `robot/Turret.java` to compile, which needs `Utils/ShooterTables.java`.

---

## ThriftyCam (`Vision.java`)

- **Hardware name:** `Webcam 1`.
- **The catch:** this camera is **black and white**. It can't see colour. So it finds
  POLLEN by looking for **bright, round blobs**, because yellow should look very bright
  in grey and red or blue balls darker. **Nobody has checked that idea on the real field yet.**
- **How it decides "that's a ball"**, one filter at a time:
  1. Bright enough?
  2. Right size?
  3. Round enough?
  4. Right size **for where it is in the picture**? (Closer balls are lower in the picture and bigger.)
  5. Seen in several frames in a row? (This gets rid of one-frame flickers.)
- **All its settings are NaN today, so it finds nothing** until tuned with
  **Tune: V2 Camera**.
- **Used by:** only **Tune: V2 Camera**. Not in V2 TeleOp.
- It **can't tell our red/blue balls from the other alliance's**. It only finds yellow POLLEN.

### The "brain" part: `Vision.FloorVision`
The math behind ThriftyCam: the blob filters above, "which ball is closest?" (the
biggest one), how far left or right a ball is, and turning a pixel into a spot on the
floor. Tested on a laptop. The camera-mount measurements it needs (height, tilt)
don't exist yet.

---

## ⚠️ Match rules for cameras

- **Don't open the camera stream on the Driver Hub during a match** (rule R704.D). Only
  **Tune: V2 Camera** turns the picture on, and it's a pit tool.
- The camera code (`Vision.java`) and the TeleOp files have no Dashboard code in them (tests check both).

---

## Possible problems (not tested yet)

- The black-and-white camera may see red balls, lights or sunlight as very bright (infrared).
- Shiny spots on balls, the floor or walls can look like a ball.
- Lighting changes at each venue. Set the exposure by hand once it's tuned.
- Processing the camera picture uses Control Hub power, which could slow the robot's loop.
