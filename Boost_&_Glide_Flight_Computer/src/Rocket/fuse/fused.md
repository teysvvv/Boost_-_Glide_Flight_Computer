# Velocity estimation spec

This file describes the code as of commit `81aa4f1` (2026-12-29). It replaces the Option A spec.

## Build status: mid-refactor, will not compile

The complementary filter was removed, but some references remain.

| Where | Problem |
|---|---|
| `fuse/VelocityFusion.h` | still includes the deleted `ComplementaryVelocity.h` |
| `fuse/VelocityFusion.h` / `.cpp` | header declares `reset()`, `.cpp` defines `reset(float h0)` |
| `fuse/VelocityFusion.cpp` | calls `kalman_.reset(h0)`, but `KalmanVelocity::reset()` takes no argument |
| `main.cpp` | calls `fusion.predict(a, dt, lastVBaro)` with 3 arguments; it takes 2 |
| `main.cpp` | still calls `fusion.compV()` and fills `rec.comp_v` |

## Conventions

```
WORLD FRAME: z up, gravity default (0, 0, -9.81)   <- NOT yet NED; x/y directions unverified
UNITS:       m/s^2, rad/s, m, s
QUATERNION:  (w, x, y, z), used as body -> world   <- confirm with a tilt test
R_gb:        body -> world
g_g:         gravity in the world frame (points down)
a_b:         accelerometer reading, body frame
a_g:         acceleration, world frame
```

The drivers return acceleration in g and gyro in deg/s. `main.cpp` converts both before the math.

## Physics

1. Velocity in the two frames: `v_g = R v_b`.
2. Differentiate with the product rule: `a_g = R_dot v_b + R v_b_dot`.
3. Substitute `R_dot = R [w]x`: `a_g = R (w x v_b + v_b_dot)`.
4. The accelerometer measures specific force, not `v_b_dot`: `a_b = v_b_dot + w x v_b - R^T g_g`.
5. Solve for `v_b_dot`: `v_b_dot = a_b + R^T g_g - w x v_b`.
6. Substitute step 5 into step 3. `+ w x v_b` and `- w x v_b` cancel, leaving `a_g = R (a_b + R^T g_g)`.
7. `R` is a rotation, so `R R^T = I`. Result: `a_g = R a_b + g_g`.

The code uses step 7 directly (`AccelEstimator`). It needs no `v_b` and no gyro.

## Rest calibration (`Estimation/FrameRef`)

```
200 samples, 10 ms apart, after a 1 s settle
g_g    = average of ( -R_gb * a_b )
spread = largest per-axis standard deviation of a_b
valid  = enough samples AND spread <= 1.0 AND | |g_g| - 9.81 | <= tol
         tol = 0.5 (low-g), 1.2 (high-g)
if not valid: g_g = (0, 0, -9.81)
```

Each accelerometer gets its own `g_g`, so a constant offset is absorbed for the calibration pose only. It does not rotate with the board, so error returns when the board tilts.

## Accelerometer velocity (`Estimation/AccelerometerVelocity`)

```
if dt <= 0 or dt > 0.2:  skip, forget the previous sample
else if previous exists: v += 0.5 * (a_prev + a_g) * dt     # trapezoid
else:                    v += a_g * dt                      # first step
```

It runs separately for the low-g and high-g sensors.

## Barometer velocity (`Estimation/BaroVelocity`)

Least-squares slope of altitude against time over the last 16 accepted samples. Samples less than 0.02 s apart are ignored.

```
v_baro = sum((t_i - t_mean)(h_i - h_mean)) / sum((t_i - t_mean)^2)
```

## Kalman filter (`fuse/KalmanVelocity`)

State: height `h` and vertical velocity `v`. Start: `h = v = 0`, `P = identity`.

Predict, every loop, with `a = a_g.z`:

```
h += v*dt + 0.5*a*dt^2        # h first, so it uses the old v
v += a*dt
P00 += dt*(P10 + P01) + dt^2*P11 + ACC_VAR*dt^4/4
P01 += dt*P11 + ACC_VAR*dt^3/2
P10 += dt*P11 + ACC_VAR*dt^3/2
P11 += ACC_VAR*dt^2
```

Correct, on each successful barometer read, with altitude `z`:

```
y = z - h
S = P00 + BARO_VAR
K0 = P00/S,  K1 = P10/S
h += K0*y,   v += K1*y
P11 -= K1*P01
P10 -= K1*P00
P01 *= (1 - K0)
P00 *= (1 - K0)
```

`ACC_VAR = 0.05` and `BARO_VAR = 0.05` are placeholders to tune.

## Main loop

```
read high-g, then low-g (accel, gyro, quaternion)
a_g_low  = R a_b_low  + g_g_low
a_g_high = R a_b_high + g_g_high          # same R for both
use high-g for the Kalman predict if any low-g axis > 3.5 g
predict if 0 < dt < 0.2
flying = true after 3 samples in a row with |a_g_low| > LATCH_ACC (20 m/s^2)
if pad reset enabled, not flying, and still (|a_g| < 0.5, |w| < 0.05): zero the accel velocities
else: integrate the accel velocities
on baro read: update v_baro, Kalman correct
read GPS, fill LogRecord, log, flush once per second
```

`DISABLE_PAD_RESET = true` at present (for elevator and walking tests). The pad reset does not touch the Kalman filter. `lastVBaro` was for the removed filter.

## Open items

1. Fix the build errors above.
2. Convert to NED (down positive): world frame, `g_g` default, Kalman sign and barometer altitude must change together.
3. Verify the quaternion direction and world axes with a tilt test.
4. Initialise the Kalman `h`, `v` and `P` from rest data.
5. Replay the at-rest log: velocity should stay near 0.
