# Prism/ — LED driver from goBILDA (don't edit)

> **Plain-English guide.** Where the code came from, its license and vendor notes are in
> [DETAILS.md](DETAILS.md).

---

## What is this folder?

Code written by **goBILDA** (not us) that talks to the **goBILDA Prism**, the little
box that controls our status LED strips. We copied it in **exactly as it was**.

⚠️ **Don't edit these files.** To update them, copy in a newer version from goBILDA
and re-run the unit tests.

| File | What it is |
|---|---|
| `GoBildaPrismDriver.java` | Talks to the Prism box over I2C (the same kind of cable as many sensors) |
| `PrismAnimations.java` | Light effects the Prism can play by itself: solid, blink, rainbow and more |
| `Color.java` | Colour names like `RED`, `GREEN`, `BLUE` |
| `Direction.java` | Forward or backward (used by some animations) |

---

## Who uses it?

Our `Utils/Leds.java` (`PrismLeds`). Config Check also reads its device ID. It picks a colour from what the robot is doing.
`LedStatus` in that file lists what each colour means. We only use two
effects: **solid** and **slow blink**.

## Good to know

- In the robot configuration, the Prism shows up as its own device type, named `prism`.
- The Prism can play a saved start-up light show when the robot powers on, before
  any of our code runs. Check what it shows.
- It sets its I2C bus to a faster speed (400 kHz), which also affects other devices on
  that same bus.
