# Utils/

Small helper classes with no hardware of their own.

| Class | What it is | Status |
|---|---|---|
| `Aliance` | Which alliance we're on: `BLUE` or `RED`. | Ready to use. |
| `Interpolator` | A lookup table that estimates a value at any (x, y) field position. | Ready to use. |
| `ShooterTables` | Fills Turret's lookup tables. | **Empty old-robot scaffolding.** |

---

## Aliance

An enum with two values, `Aliance.BLUE` and `Aliance.RED`. Code that behaves
differently per alliance (aiming targets, AprilTag IDs) takes one of these.

**Gotcha:** the name is misspelled (`Aliance`, one "l"), and code must use it
exactly as spelled.

---

## Interpolator

A 2D lookup table. You add measured points (x, y → value), then ask for the value
at any (x, y). It's used for things like "at this spot on the field, what
shooter speed works?"

**Key methods**
- `addPoint(x, y, value)`: add one measured point.
- `get(x, y)`: estimate the value at (x, y). It takes the **4 closest points**
  and averages them, giving closer points much more weight (inverse distance
  squared). If (x, y) is almost exactly on a point, it returns that point's value.

**Gotchas**
- `get()` **throws `IllegalStateException`** if no points have been added.
- The class comment says "Nearest Neighbor". That's out of date: it's the
  weighted 4-point average described above.
- It sorts every point on each `get()` call. That's fine for small tables.

---

## ShooterTables

> **Status: old-robot scaffolding, currently empty.** The old robot's data points
> were removed. Points are to be re-collected for V2.

Four static methods each fill one `Interpolator` for `robot/Turret`:
`loadBlueShooter`, `loadBlueHood`, `loadRedShooter`, `loadRedHood`.
Each method currently contains only a comment, so they add nothing.

**Gotcha:** because these tables are empty,
`Turret.distanceToVelocity()` and `Turret.distanceToPosition()` throw an
exception until points are added.
