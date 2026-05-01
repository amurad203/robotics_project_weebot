from controller import Robot

TIME_STEP = 32
MAX_SPEED = 9.53

SENSOR_THRESHOLD = 500
FORWARD_SPEED = 0.78 * MAX_SPEED
TURN_SPEED = 0.62 * MAX_SPEED
REVERSE_SPEED = -0.55 * MAX_SPEED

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


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def set_speed(left, right):
    left_motor.setVelocity(clamp(left, -MAX_SPEED, MAX_SPEED))
    right_motor.setVelocity(clamp(right, -MAX_SPEED, MAX_SPEED))


def move_for_time(duration, left, right):
    start = robot.getTime()
    set_speed(left, right)
    while robot.step(TIME_STEP) != -1:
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
while robot.step(TIME_STEP) != -1:
    step_count += 1

    raw, FL, C, FR, RL, RR = read_groups()
    front_band = max(raw[1], raw[2], raw[3])
    obstacle_ahead = front_band > SENSOR_THRESHOLD

    action = 'FORWARD'
    if obstacle_ahead:
        action = 'AVOID'
        avoid_obstacle(FL, FR)
    else:
        set_speed(FORWARD_SPEED, FORWARD_SPEED)

    if step_count % DEBUG_EVERY == 0:
        print(
            f"[DEBUG] t={robot.getTime():.2f}s action={action} "
            f"front_band={front_band:.1f} obstacle_ahead={obstacle_ahead} "
            f"FL={FL:.1f} C={C:.1f} FR={FR:.1f} RL={RL:.1f} RR={RR:.1f} "
            f"raw={[round(v,1) for v in raw]}"
        )
