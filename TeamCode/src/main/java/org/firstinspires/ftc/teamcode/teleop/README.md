# teleop/ — driving the robot

> **Plain-English guide.** Every status, telemetry line and placeholder is in
> [DETAILS.md](DETAILS.md). Read this page first.

**Nothing here has run on the real V2 robot yet.**

---

## What is this folder?

The programs a driver picks on the Driver Hub to drive the robot by hand.

| Name on the Driver Hub | File | Use it for |
|---|---|---|
| **V2 Drive Only** | `V2DriveOnly.java` | The **very first** drive test. Only the wheels, at 30% speed. |
| **V2 TeleOp** | `V2TeleOp.java` | The real match program: driving, intake, shooter, turret, wedge, LEDs. |

---

## V2 Drive Only

- Starts **only the 4 drive wheels**. No other part can get in the way.
- Every stick is multiplied by `FIRST_TEST_SCALE` to slow it down. ⚠️ **Right now it's set
  to `1`, which means FULL speed.** The code comment says to keep it low (for example `0.3`)
  for the first test. Lower it before the first drive.
- Left stick = drive and strafe. Right stick left/right = turn.
- If a wheel motor is missing, it shows `DRIVETRAIN NOT CONFIGURED` and does nothing.

---

## V2 TeleOp

### The two modes
The robot is always in one of two modes. **Right bumper** switches between them.

| Mode | What the robot does |
|---|---|
| **INTAKE** | Collects balls. The intake and transfer run, and the gate stays closed. Stops collecting at 4 balls. The turret faces forward. |
| **SHOOT** | Gets ready to shoot. The flywheel spins up and the turret aims. Press fire to shoot. When the robot is empty, it goes back to INTAKE by itself. |

### Buttons (gamepad 1)

**Before Start (during Init):**

| Button | Does |
|---|---|
| Dpad up | Pick **BLUE** alliance (the default) |
| Dpad down | Pick **RED** alliance |
| **Hold Cross** | **Home the turret.** First turn the turret by hand to face forward. This only tells the code "it's facing forward now". Nothing moves. |

**After Start:**

| Button | Does |
|---|---|
| Left stick | Drive forward, back and sideways |
| Right stick (left/right) | Turn |
| **Right bumper** | Switch INTAKE ↔ SHOOT |
| Left bumper | Switch which target CELL we aim at |
| **Square (hold)** | **Fire**: opens the gate and feeds the balls, but only when the flywheel is READY |
| Cross (hold) | **Fire override**: fires even if the flywheel isn't READY (SHOOT mode only) |
| Right trigger (hold) | Run the intake by hand |
| Left trigger (hold) | Run the intake backwards (spit balls out) |
| Circle (hold) | Run the transfer backwards |
| Triangle | Reset the ball count to 0 |
| Dpad right | Flip the flower wedge up/down |
| Dpad up | **Corner reset**: fixes the robot's position (see below) |

You feel **one rumble** when the flywheel is READY.

### Corner reset (Dpad up)
Use this if the robot "thinks" it's somewhere it isn't.
1. Back the robot's **intake** into **your alliance's corner**. Face 0° on Blue, or 180° on Red.
2. Press **Dpad up**. The robot's position is set to the corner.

The corner numbers worked on the old robot. **Check them on the BIOBUZZ field.**

### What happens when you press...

| Button on the Driver Hub | What the code does |
|---|---|
| **Init** | Finds every motor, servo and sensor and resets the position to 0, 0, 0. **Nothing moves** (rule G403). **Keep the robot still.** |
| **Start** | Everything runs. On the first loop the gate is sent to closed. |
| **Stop** | All motors go to 0. Servos stay where they are. |

### Reading the screen
The Driver Hub shows lines like `Turret status`, `Intake status`, `Flywheel status` and
`Balls 2 / 4`. Words in CAPITALS usually explain **why something isn't moving**, for example:

| You see | It means |
|---|---|
| `TURRET: not configured (...)` | A turret part is missing from the robot configuration. Driving still works. |
| `NOT_HOMED` | You didn't hold Cross during Init |
| `LIMITS_UNSET`, `PIVOT_UNSET`, `TURRET GUARD UNSET` | Turret numbers aren't measured yet |
| `Balls UNAVAILABLE` | The entry sensor is missing or not tuned, so you can only run the intake by hand |
| `ENTRY BEAM STUCK BLOCKED` | Something is sitting in front of the entry sensor |
| `closed only: OPEN_POS unset, firing blocked` | The gate's open position isn't measured yet |
| `FLYWHEEL ENCODERS DEAD` | The flywheel isn't reading any speed. Power is off until you leave SHOOT. |
| `WEDGE POSITIONS UNSET` | The wedge's up and down positions aren't measured yet |
| `TURRET RUNAWAY_...` / `STALE_...` | The turret safety guard tripped. Restart the OpMode and home again. |

---

## ⚠️ Watch out on the first tests (robot on blocks, hand on STOP)

1. **Once the ball sensors are tuned, the intake runs by itself** in INTAKE mode, from
   the moment you press Start, with no button held. That's the design, but it surprises people.
2. **The turret servos get "power 0" every loop.** If a servo's center point is slightly
   off, the turret can **creep** even at 0. If it does, the servo needs trimming
   (see Tune: V2 Turret).
3. Holding a button while you press Start doesn't count. Let go and press it again.

---

## What works today, and what doesn't

With today's placeholder values (nothing measured yet):

- ✅ Driving
- ✅ Intake motor (only while you hold a trigger)
- ✅ Gate goes to closed on Start
- ❌ Turret, transfer, flywheel, hood and wedge can't move. Their numbers aren't measured yet.
- ❌ Firing is blocked (the gate's open position isn't set)
- ❌ No Autonomous yet. Shoot-on-the-move isn't wired in.

The numbers get filled in with the tools in [`tuning/`](../tuning/README.md), in the order
in `BUILD_DAY_CHECKLIST.md`.
