# Velocity estimation spec (Option A)

This file is the source of truth. The code in Estimation/ follows it.

## Conventions

```
WORLD FRAME: ENU (x=East, y=North, z=Up)     <- verify the BNO055 world axes with the flat-board test
UNITS:       m/s^2, rad/s, seconds           <- convert in the drivers / main.cpp BEFORE the math, never inside it
G_UP:        [0, 0, +9.81]                   <- what a still accelerometer reads (world frame)
G_VEC:       [0, 0, -9.81]                   <- the gravity vector itself: points down, -z in ENU. G_VEC = -G_UP
QUATERNION:  q = (w, x, y, z), assumed body -> world   <- direction UNCONFIRMED, settled by the tilt test
R:           R_gb = body -> world. Its inverse is transpose(R), because R is orthogonal.
```

## Physics (why the formulas are what they are)

```
v_world = R * v_body
differentiate (product rule, R_dot = R [w]x):
    a_world = R (w x v_body) + R v_dot_body                    <- the senior's formula
the accelerometer does NOT output v_dot_body. It outputs specific force:
    f_body  = v_dot_body + w x v_body - g_body                 (g_body = R^T * G_VEC)
solve for v_dot_body:
    v_dot_body = f_body + g_body - w x v_body
substitute (the w x v_body terms cancel):
    a_world = R f_body + G_VEC                                 <- Option B, the shortcut
Option A computes the long form (needs v_body) and returns v_body as a by-product.
Option B is used as a debug cross-check only.
```

## Math helpers (common/math3d)

```
normalize(q):
    n = sqrt(w^2 + x^2 + y^2 + z^2)
    if n is ~0: return identity       # cannot divide by zero
    return q / n                      # rotation needs unit length; float error makes it drift off 1

quatToR(q):                           # q assumed normalized
    build the 3x3 matrix from the formula
    return R                          # R maps body-frame vectors into the world frame

rotate(R, v):
    return R * v                      # three dot products, one per output axis

enuToNed(v):                          # optional, for matching the book
    return [ v.y, v.x, -v.z ]         # N = y, E = x, D = -z
```

## Estimator state (one estimator per accelerometer)

```
STATE: bias_body[3], v_world[3]       # a_world is an output of each step

init(G_VEC):
    v_world = 0, bias_body = 0

calibrateBias(R, f_samples[]):        # board still, many samples
    f_mean     = average(f_samples)   # averaging cancels random noise, keeps the constant offset
    f_expected = transpose(R) * G_UP  # what a perfect sensor would read at rest
    bias_body  = f_mean - f_expected
    # why body frame: bias belongs to the sensor, so it rotates with the board
    # caveat: this also absorbs any tilt error in q for this one pose
    # FrameRef already gives f_mean_b, so bias_body = f_mean_b - transpose(R) * G_UP

update(R, f_body, w_body, dt):
    if dt <= 0 or dt > DT_MAX: return                  # a bad timestamp would add a huge fake velocity
    f_corr    = f_body - bias_body                     # remove sensor offset first, in the sensor's axes
    R_T       = transpose(R)
    v_body    = R_T * v_world                          # step 2: from the PREVIOUS step's velocity
    g_body    = R_T * G_VEC                            # step 3
    wxv       = cross(w_body, v_body)
    vdot_body = f_corr + g_body - wxv                  # step 4
    a_world   = rotate(R, wxv) + rotate(R, vdot_body)  # step 5
    v_world   = v_world + a_world * dt                 # step 6: Euler; trapezoid is a later upgrade
    # debug check:  a_B = rotate(R, f_corr) + G_VEC;  check_err = |a_world - a_B|  (must be ~0)
    # check_err catches coding slips in steps 2-5. It does NOT catch a wrong G_VEC sign
    # or a wrong quaternion direction. Those show up as v_world drifting on a still board.
```

## Main loop

```
setup():
    init sensors
    estBno.init(G_VEC), estAdxl.init(G_VEC)

every loop:
    read BNO055: quaternion q, accel f_bno [g], gyro w [deg/s]     (ONE read, same moment)
    read ADXL375: accel [g]
    f_bno  = f_bno * G_TO_MS2
    f_adxl = mapAxes(adxl_raw) * G_TO_MS2            # axis map (R_align) + unit convert, from config
    w_body = w * DEG_TO_RAD
    R  = quatToR(normalize(q))
    dt = (t_now - t_prev); t_prev = t_now            # convert the timestamp unit to seconds
    bnoEst.update(R, f_bno,  w_body, dt)
    adxlEst.update(R, f_adxl, w_body, dt)            # SAME R for both, so any difference is the accelerometer
    log raw samples (incl. quaternion) + a_world, v_world, check_err for both
```

## Barometer check

```
on a FRESH baro reading only (flag baro_new):
    v_baro = (h_new - h_old) / (t_new - t_old)       # then low-pass it: differencing noisy altitude amplifies noise
compare v_baro with v_world.z (ENU z is up, so the sign matches dh/dt)
use as a sanity check first, not as a correction
```

## Order of work

```
1. compile, then replay the at-rest log:  v_world must stay near 0
2. still test on the board, then tilt test (settles G_VEC sign and quaternion direction)
3. HighG offset correction (calibrateBias), then the second estimator
4. combine the two accelerometers, add the baro comparison
```

## Orientation is not a position vector

Orientation is the rotation itself, which is the matrix R.
Position, velocity and acceleration are the vectors that R rotates.
