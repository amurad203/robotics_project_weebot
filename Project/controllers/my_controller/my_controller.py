from controller import Robot
import math

TIME_STEP = 32
MAX_SPEED = 9.53

SENSOR_THRESHOLD = 500
FORWARD_SPEED = 0.78 * MAX_SPEED
TURN_SPEED = 0.62 * MAX_SPEED
REVERSE_SPEED = -0.55 * MAX_SPEED
HEADING_KP = 3.8
MAX_HEADING_STEER = 0.35 * MAX_SPEED
# Positive value nudges robot left if it naturally drifts right.
HEADING_BIAS = 0.10
GOAL_LEFT_OFFSET_RAD = 0.18
WHEEL_RADIUS = 0.021

# Hard-coded destination in local start frame:
# X = forward along goal heading, Y = left offset from that line.
GOAL_LOCAL_X = 3.40
GOAL_LOCAL_Y = 0.15
GOAL_TOL = 0.12
RIGHT_WHEEL_TRIM = 0.18

BACKUP_TIME = 0.22
TURN_TIME = 0.52
BYPASS_TIME = 0.90
RETURN_TIME = 0.42

DEBUG_EVERY = 8

robot = Robot()

left_motor = robot.getDevice('motor.left')
right_motor = robot.getDevice('motor.right')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

sensors = []
for i in range(7):
    s = robot.getDevice(f'prox.horizontal.{i}')
    s.enable(TIME_STEP)
    sensors.append(s)

compass = robot.getDevice('compass')
compass.enable(TIME_STEP)

current_left_cmd = 0.0
current_right_cmd = 0.0
pose_x = 0.0
pose_y = 0.0
last_pose_time = robot.getTime()
last_valid_heading = 0.0


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def set_speed(left, right):
    global current_left_cmd, current_right_cmd
    current_left_cmd = clamp(left, -MAX_SPEED, MAX_SPEED)
    current_right_cmd = clamp(right + RIGHT_WHEEL_TRIM, -MAX_SPEED, MAX_SPEED)
    left_motor.setVelocity(current_left_cmd)
    right_motor.setVelocity(current_right_cmd)
    return current_left_cmd, current_right_cmd


def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def get_heading():
    v = compass.getValues()
    heading = math.atan2(v[0], v[2])
    if not math.isfinite(heading):
        return None
    return heading


def drive_with_heading_hold(target_heading, fallback_heading):
    heading = get_heading()
    if heading is None:
        heading = fallback_heading

    err = normalize_angle(target_heading - heading)
    if not math.isfinite(err):
        # Last-resort safety: keep moving straight, avoid NaN steer.
        set_speed(FORWARD_SPEED, FORWARD_SPEED)
        return 0.0, fallback_heading

    steer = clamp(HEADING_KP * err + HEADING_BIAS, -MAX_HEADING_STEER, MAX_HEADING_STEER)
    set_speed(FORWARD_SPEED - steer, FORWARD_SPEED + steer)
    return err, heading


def update_pose():
    global pose_x, pose_y, last_pose_time, last_valid_heading
    now = robot.getTime()
    dt = now - last_pose_time
    if dt <= 0.0:
        return
    last_pose_time = now

    heading = get_heading()
    if heading is None:
        heading = last_valid_heading
    else:
        last_valid_heading = heading

    v_left = current_left_cmd * WHEEL_RADIUS
    v_right = current_right_cmd * WHEEL_RADIUS
    v = 0.5 * (v_left + v_right)
    pose_x += v * math.cos(heading) * dt
    pose_y += v * math.sin(heading) * dt


def move_for_time(duration, left, right):
    start = robot.getTime()
    set_speed(left, right)
    while robot.step(TIME_STEP) != -1:
        update_pose()
        if robot.getTime() - start >= duration:
            break
    set_speed(0.0, 0.0)


def read_groups():
    vals = [s.getValue() for s in sensors]
    fl = max(vals[0], vals[1])
    c = vals[2]
    fr = max(vals[3], vals[4])
    rl = vals[5]
    rr = vals[6]
    return vals, fl, c, fr, rl, rr


def avoid_obstacle(front_left, front_right):
    # Pick freer side: if right is more blocked, turn left.
    turn_left = front_right > front_left

    move_for_time(BACKUP_TIME, REVERSE_SPEED, REVERSE_SPEED)

    if turn_left:
        move_for_time(TURN_TIME, -TURN_SPEED, TURN_SPEED)
    else:
        move_for_time(TURN_TIME, TURN_SPEED, -TURN_SPEED)

    move_for_time(BYPASS_TIME, FORWARD_SPEED, FORWARD_SPEED)

    if turn_left:
        move_for_time(RETURN_TIME, TURN_SPEED, -TURN_SPEED)
    else:
        move_for_time(RETURN_TIME, -TURN_SPEED, TURN_SPEED)

    move_for_time(0.30, FORWARD_SPEED, FORWARD_SPEED)


step_count = 0
target_heading = get_heading()
if target_heading is None:
    target_heading = 0.0
target_heading = normalize_angle(target_heading + GOAL_LEFT_OFFSET_RAD)
last_valid_heading = target_heading
while robot.step(TIME_STEP) != -1:
    step_count += 1
    update_pose()

    raw, FL, C, FR, RL, RR = read_groups()
    front_band = max(raw[1], raw[2], raw[3])
    obstacle_ahead = front_band > SENSOR_THRESHOLD

    # Convert world odometry to local frame aligned with target heading.
    dx = pose_x
    dy = pose_y
    local_x = dx * math.cos(target_heading) + dy * math.sin(target_heading)
    local_y = -dx * math.sin(target_heading) + dy * math.cos(target_heading)
    dist_to_goal = math.hypot(local_x - GOAL_LOCAL_X, local_y - GOAL_LOCAL_Y)
    if dist_to_goal <= GOAL_TOL:
        set_speed(0.0, 0.0)
        print(
            f"[GOAL] Reached destination local=({local_x:.2f},{local_y:.2f}) "
            f"target=({GOAL_LOCAL_X:.2f},{GOAL_LOCAL_Y:.2f})"
        )
        break

    action = 'FORWARD'
    heading_err = 0.0
    if obstacle_ahead:
        action = 'AVOID'
        avoid_obstacle(FL, FR)
    else:
        heading_err, last_valid_heading = drive_with_heading_hold(
            target_heading, last_valid_heading
        )

    if step_count % DEBUG_EVERY == 0:
        print(
            f"[DEBUG] t={robot.getTime():.2f}s action={action} "
            f"heading_err={heading_err:.3f} "
            f"local=({local_x:.2f},{local_y:.2f}) d_goal={dist_to_goal:.2f} "
            f"front_band={front_band:.1f} obstacle_ahead={obstacle_ahead} "
            f"FL={FL:.1f} C={C:.1f} FR={FR:.1f} RL={RL:.1f} RR={RR:.1f} "
            f"raw={[round(v,1) for v in raw]}"
        )