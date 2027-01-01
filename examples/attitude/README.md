# Quaternion attitude scene (D42)

Run this example from the repository root with a Qt 6 installation that
includes Qt Quick, Controls (Basic), Layouts and Qt Quick 3D. Put that
installation's `bin` directory on your path and use a hardware renderer.

```sh
cd examples/attitude
qml Main.qml
```

Tested with Qt 6.9.0 on macOS 27.0 (Apple M3 Pro, Metal). The example
uses built-in primitives. It needs no SDF build, cockpit or telemetry.
With Qt Quick Test installed, run `qmltestrunner -input tests` in the same
directory to check the controls and the resulting body directions.

## Reading the scene

The arrows mark the positive Moon-Centered Inertial (MCI) axes. The camera
and arrows stay fixed. The orange nose marks body +X and the single blue
panel extends along body +Y, following the [lander convention](../../ui/Resources/configs/lander.json)
of +X forward, +Y right and +Z down. At identity the spacecraft body frame
(SBF) aligns with MCI. Each button selects an absolute attitude from
identity, so repeated clicks leave the body in the same orientation.

| Rotation | Nose in MCI | Panel in MCI |
| --- | --- | --- |
| Identity | +X | +Y |
| +90° X | +X | +Z |
| −90° X | +X | −Z |
| +90° Y | −Z | +Y |
| −90° Y | +Z | +Y |
| +90° Z | +Y | −X |
| −90° Z | −Y | +X |

## Quaternion convention

The displayed unit quaternion `(w, x, y, z)` is the active SBF-to-MCI
rotation, matching [`IB_Orientation`](../../interface/TelemetryDTO.h).
The scalar comes first. Identity is `(1, 0, 0, 0)` and a positive quarter
turn about Y is `(1/√2, 0, 1/√2, 0)`.

Both frames and the Qt scene are right-handed. We model forward as Qt −Z,
right as Qt +X and down as Qt −Y. The same basis change
`C(x, y, z) = (y, −z, −x)` applies to both the body and world coordinates.
The renderer therefore needs `C R C⁻¹`. Since C is a proper rotation,
`toRenderer` applies it only to the quaternion's vector part and binds the
result directly to the body's `rotation`.

For a future Eigen input, use the named components
`Qt.quaternion(q.w(), q.y(), -q.z(), -q.x())` at the rendering boundary.
Eigen's `coeffs()` stores the scalar last. No inversion or Euler angles
are needed.

## Identity

![Nose along +X and panel along +Y](identity.png)

## Pitch +90°

![Nose along −Z and panel along +Y](pitch-positive.png)
