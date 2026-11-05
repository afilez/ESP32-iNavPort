#!/usr/bin/env python3
"""Generate the deterministic T3 scenario logs.

The generator is a build-time tool only; the checked-in CSV files are what the
harness consumes. A fixed seed removes run-to-run variation.
"""

import math
import os
import random

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scenarios")

IMU_PERIOD_MS = 2
RC_PERIOD_MS = 20
GNSS_PERIOD_MS = 100

ACCEL_FS_COUNTS = 2048
GYRO_COUNTS_PER_DPS = 32768 // 2000

IMU_HEADER = (
    "time_ms,ax,ay,az,gx,gy,gz,truth_roll_cdeg,truth_pitch_cdeg,"
    "i2c_present,baro_ut,baro_raw24,baro_truth_alt_cm"
)
RC_HEADER = "time_ms," + ",".join("ch%d" % i for i in range(1, 17))
GNSS_HEADER = "time_ms,lat_e7,lon_e7,alt_mm,speed_cms,course_cdeg"

AC1, AC2, AC3, AC4, AC5, AC6, B1, B2, MB, MC, MD = (
    408, -72, -14383, 32741, 32757, 23153, 6190, 4, -32768, -8711, 2868
)
BARO_UT = 27898


def bmp_pressure(ut, up, oss):
    x1 = ((ut - AC6) * AC5) >> 15
    denom = x1 + MD
    x2 = (MC << 11) // denom
    b5 = x1 + x2
    b6 = b5 - 4000
    x1 = (B2 * ((b6 * b6) >> 12)) >> 11
    x2 = (AC2 * b6) >> 11
    x3 = x1 + x2
    b3 = ((((AC1 * 4 + x3) << oss) + 2) >> 2)
    x1 = (AC3 * b6) >> 13
    x2 = (B1 * ((b6 * b6) >> 12)) >> 16
    x3 = (x1 + x2 + 2) >> 2
    b4 = (AC4 * (x3 + 32768)) >> 15
    b7 = (up - b3) * (50000 >> oss)
    if b7 < 0x80000000:
        pressure = (b7 * 2) // b4 if b7 >= 0 else -((-b7 * 2) // b4)
    else:
        pressure = (b7 // b4) * 2
    x1 = (pressure >> 8) * (pressure >> 8)
    x1 = (x1 * 3038) >> 16
    x2 = (-7357 * pressure) >> 16
    return pressure + ((x1 + x2 + 3791) >> 4)


def solve_raw(target_pa):
    low, high = 8000000, 10000000
    while low < high:
        mid = (low + high) // 2
        if bmp_pressure(BARO_UT, mid >> 6, 2) < target_pa:
            low = mid + 1
        else:
            high = mid
    return low


BARO_GROUND_RAW = solve_raw(101325)
BARO_STEP_RAW = solve_raw(101289)
BARO_GROUND_PA = bmp_pressure(BARO_UT, BARO_GROUND_RAW >> 8, 0)
BARO_STEP_PA = bmp_pressure(BARO_UT, BARO_STEP_RAW >> 6, 2)
BARO_STEP_CM = (BARO_GROUND_PA - BARO_STEP_PA) * 8324 // 1000


def cm_to_e7(cm):
    num = 1000000000
    den = 1111949266
    if cm >= 0:
        return (cm * num + den // 2) // den
    return -((-cm * num + den // 2) // den)


def euler_to_raw(roll_cdeg, pitch_cdeg, roll_rate_dps, pitch_rate_dps,
                 noise, rng, yaw_rate_dps=0.0):
    roll = math.radians(roll_cdeg / 100.0)
    pitch = math.radians(pitch_cdeg / 100.0)
    ax = -math.sin(pitch) * ACCEL_FS_COUNTS
    ay = math.sin(roll) * math.cos(pitch) * ACCEL_FS_COUNTS
    az = math.cos(roll) * math.cos(pitch) * ACCEL_FS_COUNTS
    gx = roll_rate_dps - yaw_rate_dps * math.sin(pitch)
    gy = (pitch_rate_dps * math.cos(roll) +
          yaw_rate_dps * math.sin(roll) * math.cos(pitch))
    gz = (-pitch_rate_dps * math.sin(roll) +
          yaw_rate_dps * math.cos(roll) * math.cos(pitch))
    gx *= GYRO_COUNTS_PER_DPS
    gy *= GYRO_COUNTS_PER_DPS
    gz *= GYRO_COUNTS_PER_DPS
    values = [ax, ay, az, gx, gy, gz]
    if noise:
        values = [v + rng.gauss(0.0, noise[i]) for i, v in enumerate(values)]
    return [int(round(v)) for v in values]


def imu_scenario(name, duration, pose, seed=1, noise=True,
                 baro_step_ms=None, fault_ms=None):
    rng = random.Random(seed)
    sigma = [3.0, 3.0, 3.0, 1.0, 1.0, 1.0] if noise else [0.0] * 6
    lines = [IMU_HEADER]
    for t in range(0, duration, IMU_PERIOD_MS):
        roll, pitch, roll_rate, pitch_rate = pose(t)
        values = euler_to_raw(roll, pitch, roll_rate, pitch_rate, sigma, rng)
        present = 1 if fault_ms is None or t < fault_ms else 0
        if baro_step_ms is not None:
            if t < baro_step_ms:
                raw, truth = BARO_GROUND_RAW, 0
            else:
                raw, truth = BARO_STEP_RAW, BARO_STEP_CM
            baro = ",%d,%d,%d" % (BARO_UT, raw, truth)
        else:
            baro = ",,,"
        lines.append(
            "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d%s"
            % (t, values[0], values[1], values[2], values[3], values[4],
               values[5], roll, pitch, present, baro)
        )
    write(name + ".imu.csv", lines)


def rc_scenario(name, duration, mode_us=1500, throttle_us=1500,
                roll_us=1500, stop_ms=None, gap_ms=None):
    lines = [RC_HEADER]
    end = duration if stop_ms is None else min(duration, stop_ms)
    for t in range(0, end, RC_PERIOD_MS):
        if gap_ms is not None and t == gap_ms:
            continue
        channels = [1500] * 16
        channels[0] = roll_us
        channels[1] = 1500
        channels[2] = throttle_us
        channels[3] = 1500
        channels[4] = 1000 if t < 100 else 2000
        channels[5] = 1500
        channels[6] = mode_us
        lines.append("%d,%s" % (t, ",".join(str(v) for v in channels)))
    write(name + ".rc.csv", lines)


def gnss_empty(name):
    write(name + ".gnss.csv", [GNSS_HEADER])


def gnss_scenario(name, duration, position_fn, stop_ms=None):
    lines = [GNSS_HEADER]
    end = duration if stop_ms is None else min(duration, stop_ms)
    for t in range(0, end, GNSS_PERIOD_MS):
        north, east, speed, course = position_fn(t)
        lines.append(
            "%d,%d,%d,0,%d,%d"
            % (t, cm_to_e7(int(round(north))), cm_to_e7(int(round(east))),
               int(round(speed)), int(round(course)))
        )
    write(name + ".gnss.csv", lines)


def write(name, lines):
    path = os.path.join(OUT_DIR, name)
    with open(path, "w", encoding="ascii", newline="\n") as handle:
        handle.write("\n".join(lines) + "\n")


def level_pose(t):
    return 0, 0, 0.0, 0.0


def tilt_pose(t):
    if t < 500:
        return 0, 0, 0.0, 0.0
    if t < 1500:
        fraction = (t - 500) / 1000.0
        roll = 3000.0 * fraction
        pitch = 800.0 * fraction
        return roll, pitch, 30.0, 8.0
    return 3000, 800, 0.0, 0.0


def offset_pose(t):
    return 0, 0, 0.0, 0.0


AXIS_IMU_PERIOD_MS = 2
AXIS_RC_PERIOD_MS = 10
AXIS_DURATION_MS = 18500
AXIS_TAU_S = 0.4


def stick_ratio(us):
    return max(-500.0, min(500.0, float(us) - 1500.0)) / 500.0


def axis_steps_channels(t):
    channels = [1500] * 16
    channels[4] = 1000 if t < 100 else 2000
    channels[6] = 1500
    if 500 <= t < 3500:
        channels[0] = 2000
    elif 4000 <= t < 7000:
        channels[1] = 2000
    elif 7500 <= t < 10500:
        channels[3] = 2000
    elif 11000 <= t < 17000:
        channels[0] = 2000
    return channels


def axis_steps():
    rc_lines = [RC_HEADER]
    for t in range(0, AXIS_DURATION_MS, AXIS_RC_PERIOD_MS):
        channels = axis_steps_channels(t)
        rc_lines.append("%d,%s" % (t, ",".join(str(v) for v in channels)))
    write("axis_steps.rc.csv", rc_lines)

    dt = AXIS_IMU_PERIOD_MS / 1000.0
    rng = random.Random(1)
    roll = 0.0
    pitch = 0.0
    yaw = 0.0
    yaw_rate = 0.0
    lines = [IMU_HEADER]
    for t in range(0, AXIS_DURATION_MS, AXIS_IMU_PERIOD_MS):
        channels = axis_steps_channels(t)
        desired_roll = stick_ratio(channels[0]) * 45.0
        desired_pitch = stick_ratio(channels[1]) * 45.0
        desired_yaw_rate = stick_ratio(channels[3]) * 100.0
        roll_rate = (desired_roll - roll) / AXIS_TAU_S
        pitch_rate = (desired_pitch - pitch) / AXIS_TAU_S
        yaw_rate += (desired_yaw_rate - yaw_rate) * dt / AXIS_TAU_S
        roll += roll_rate * dt
        pitch += pitch_rate * dt
        yaw += yaw_rate * dt
        values = euler_to_raw(int(round(roll * 100.0)),
                              int(round(pitch * 100.0)), roll_rate,
                              pitch_rate, [0.0] * 6, rng, yaw_rate)
        lines.append("%d,%d,%d,%d,%d,%d,%d,%d,%d,1,,,"
                     % (t, values[0], values[1], values[2], values[3],
                        values[4], values[5], int(round(roll * 100.0)),
                        int(round(pitch * 100.0))))
    write("axis_steps.imu.csv", lines)
    gnss_empty("axis_steps")


def nav_path_point(legs, t_ms, amplitude_cm):
    elapsed = 0
    for start_north, start_east, end_north, end_east, leg_ms in legs:
        if t_ms <= elapsed + leg_ms:
            fraction = (t_ms - elapsed) / float(leg_ms)
            north = start_north + (end_north - start_north) * fraction
            east = start_east + (end_east - start_east) * fraction
            leg_north = end_north - start_north
            leg_east = end_east - start_east
            length = math.hypot(leg_north, leg_east)
            offset = amplitude_cm * math.sin(math.pi * fraction)
            north += offset * leg_east / length
            east -= offset * leg_north / length
            return north, east
        elapsed += leg_ms
    last = legs[-1]
    return last[2], last[3]


def nav_scenario(name, legs, duration_ms, amplitude_cm):
    points = []
    for t in range(0, duration_ms + 1, GNSS_PERIOD_MS):
        points.append(nav_path_point(legs, t, amplitude_cm))

    lines = [GNSS_HEADER]
    for index, (north, east) in enumerate(points):
        if index + 1 < len(points):
            next_north, next_east = points[index + 1]
        else:
            next_north, next_east = north, east
        delta_north = next_north - north
        delta_east = next_east - east
        speed = int(round(math.hypot(delta_north, delta_east) * 1000.0 /
                          GNSS_PERIOD_MS))
        course = math.degrees(math.atan2(delta_east, delta_north))
        course_cdeg = int(round(course * 100.0)) % 36000
        lines.append("%d,%d,%d,0,%d,%d"
                     % (index * GNSS_PERIOD_MS, cm_to_e7(int(round(north))),
                        cm_to_e7(int(round(east))), speed, course_cdeg))
    write(name + ".gnss.csv", lines)


ANGLE_STEP_DURATION_MS = 9000
ANGLE_STEP_AUTHORITY_CDEG = 4500


def angle_step():
    """Closed-loop ANGLE follow: pilot stick steps at the 45 deg inclination."""
    lines = [RC_HEADER]
    for t in range(0, ANGLE_STEP_DURATION_MS, RC_PERIOD_MS):
        if 1000 <= t < 4000:
            roll_us, pitch_us = 1833, 1667   # +30 deg roll, +15 deg pitch
        elif 4000 <= t < 7000:
            roll_us, pitch_us = 1222, 1389   # -25 deg roll, -10 deg pitch
        else:
            roll_us, pitch_us = 1500, 1500
        channels = [1500] * 16
        channels[0] = roll_us
        channels[1] = pitch_us
        channels[2] = 1500                    # cruise throttle
        channels[4] = 2000                    # ARM
        channels[6] = 1500                    # AUX2 -> ANGLE (STAB)
        lines.append("%d,%s" % (t, ",".join(str(v) for v in channels)))
    write("angle_step.rc.csv", lines)

    write("angle_step.gnss.csv", [GNSS_HEADER, "0,0,0,0,0,0"])


MANUAL_NO_IMU_DURATION_MS = 2400


def manual_no_imu():
    lines = [IMU_HEADER]
    for t in range(0, MANUAL_NO_IMU_DURATION_MS, IMU_PERIOD_MS):
        lines.append("%d,0,0,2048,0,0,0,0,0,0,,," % t)
    write("manual_no_imu.imu.csv", lines)

    lines = [RC_HEADER]
    for t in range(0, MANUAL_NO_IMU_DURATION_MS, RC_PERIOD_MS):
        if t < 400:
            mode_us, arm_us = 1000, 1000
        elif t < 800:
            mode_us, arm_us = 1500, 2000
        elif t < 1200:
            mode_us, arm_us = 2000, 2000
        else:
            mode_us, arm_us = 1000, 1000
        channels = [1500] * 16
        channels[2] = 1600
        channels[4] = arm_us
        channels[6] = mode_us
        lines.append("%d,%s" % (t, ",".join(str(v) for v in channels)))
    write("manual_no_imu.rc.csv", lines)

    gnss_empty("manual_no_imu")


def main():
    os.makedirs(OUT_DIR, exist_ok=True)

    manual_no_imu()

    imu_scenario("level_hover", 3000, level_pose)
    rc_scenario("level_hover", 3000)
    gnss_empty("level_hover")

    imu_scenario("rc_step", 3000, level_pose)
    rc_scenario("rc_step", 3000, roll_us=1800, gap_ms=2000)
    gnss_empty("rc_step")

    imu_scenario("imu_tilt", 3000, tilt_pose)
    rc_scenario("imu_tilt", 3000)
    gnss_empty("imu_tilt")

    imu_scenario("gnss_track", 4600, level_pose)
    rc_scenario("gnss_track", 4600, mode_us=2000)
    gnss_scenario(
        "gnss_track", 3100,
        lambda t: (t, 200.0 * math.sin(2.0 * math.pi * t / 1500.0),
                   100.0, 0.0),
    )

    imu_scenario("failsafe_drop", 2500, level_pose)
    rc_scenario("failsafe_drop", 2500, throttle_us=1600, stop_ms=1500)
    gnss_empty("failsafe_drop")

    imu_scenario("baro_step", 3000, level_pose, baro_step_ms=1200)
    rc_scenario("baro_step", 3000, mode_us=2000)
    gnss_scenario("baro_step", 3000, lambda t: (0.0, 0.0, 0.0, 0.0))

    imu_scenario("rth_return", 5000, level_pose)
    rc_scenario("rth_return", 5000, mode_us=2000)

    def rth_position(t):
        if t < 400:
            return 4000.0, 0.0, 0.0, 180.0
        if t < 4500:
            north = 4000.0 - 3500.0 * (t - 400) / 4100.0
        else:
            north = 500.0
        return north, 0.0, 85.0, 180.0

    gnss_scenario("rth_return", 5000, rth_position)

    imu_scenario("service_fault", 1500, level_pose, fault_ms=600)
    rc_scenario("service_fault", 1500)
    gnss_empty("service_fault")

    imu_scenario("threshold_offset", 2000, offset_pose, noise=False)
    path = os.path.join(OUT_DIR, "threshold_offset.imu.csv")
    with open(path, "r", encoding="ascii") as handle:
        lines = handle.read().splitlines()
    fixed = [lines[0]]
    for line in lines[1:]:
        fields = line.split(",")
        fields[7] = "600"
        fields[8] = "0"
        fixed.append(",".join(fields))
    write("threshold_offset.imu.csv", fixed)
    rc_scenario("threshold_offset", 2000)
    gnss_empty("threshold_offset")

    axis_steps()
    angle_step()

    imu_scenario("nav_1km", 24800, level_pose)
    rc_scenario("nav_1km", 24800, mode_us=2000)
    nav_scenario("nav_1km",
                 [(0.0, 0.0, 100000.0, 0.0, 24800)], 24800, 150.0)

    imu_scenario("nav_4wp_2km", 199800, level_pose)
    rc_scenario("nav_4wp_2km", 199800, mode_us=2000)
    nav_scenario("nav_4wp_2km",
                 [(0.0, 0.0, 200000.0, 0.0, 50000),
                  (200000.0, 0.0, 200000.0, 200000.0, 50000),
                  (200000.0, 200000.0, 0.0, 200000.0, 50000),
                  (0.0, 200000.0, 0.0, 0.0, 50000)],
                 199800, 300.0)

    print("baro ground raw=%d pa=%d" % (BARO_GROUND_RAW, BARO_GROUND_PA))
    print("baro step raw=%d pa=%d truth_cm=%d"
          % (BARO_STEP_RAW, BARO_STEP_PA, BARO_STEP_CM))


if __name__ == "__main__":
    main()
