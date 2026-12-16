# from vex import *
import math

#===============================================================# VEX V5 COMPETITION 2027
# RED ALLIANCE - AUTONOMOUS + DRIVER CONTROL
# Odometry | Dual IMU | PID | FSM | Safety | Pneumatic
#===============================================================

#===============================================================# 1. KHAI BÁO PHẦN CỨNG ROBOT 
# Khoiwr tạo Drive, Lift, Toggle, IMU, Rotation Distance, Bumper và Pneumatic #===============================================================brain = Brain()
controller = Controller()

left_front = Motor(Ports.PORT6, GearSetting.RATIO_18_1, True)
left_back = Motor(Ports.PORT7, GearSetting.RATIO_18_1, True)
right_front = Motor(Ports.PORT8, GearSetting.RATIO_18_1, False)
right_back = Motor(Ports.PORT9, GearSetting.RATIO_18_1, False)
left_drive = MotorGroup(left_front, left_back)
right_drive = MotorGroup(right_front, right_back)

lift1 = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
lift2 = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)
lift = MotorGroup(lift1, lift2)
toggle_motor = Motor(Ports.PORT15, GearSetting.RATIO_18_1, False)

front_distance = Distance(Ports.PORT3)
rear_distance = Distance(Ports.PORT10)
left_distance = Distance(Ports.PORT4)
right_distance = Distance(Ports.PORT5)

front_inertial = Inertial(Ports.PORT13)
rear_inertial = Inertial(Ports.PORT21)
base_rotation = Rotation(Ports.PORT12, True)
lift_rotation = Rotation(Ports.PORT11, False)

front_bumper_left = Bumper(brain.three_wire_port.h)
front_bumper_right = Bumper(brain.three_wire_port.c)
rear_bumper_left = Bumper(brain.three_wire_port.g)
rear_bumper_right = Bumper(brain.three_wire_port.b)

piston = DigitalOut(brain.three_wire_port.a)
piston_state = False
piston.set(False)

left_drive.set_stopping(BRAKE)
right_drive.set_stopping(BRAKE)
lift.set_stopping(HOLD)
toggle_motor.set_stopping(HOLD)

#===============================================================# 2. THÔNG SỐ ROBOT & SÂN ĐẤU 
# PID, tốc đôn, quãng đường, góc và timeout
# Cần điều chỉnh
#===============================================================WHEEL_CIRC_MM = 259.34
DRIVE_EXT_RATIO = 1.0
ROT_EXT_RATIO = 1.0
MM_PER_MOTOR_DEG = WHEEL_CIRC_MM * DRIVE_EXT_RATIO / 360.0
MM_PER_ROT_DEG = WHEEL_CIRC_MM * ROT_EXT_RATIO / 360.0

# PORT12 chi dung cho odometry neu la tracking wheel doc lap.
ODOM_USE_BASE_ROTATION = False
INVERT_ODOM_DIR = False
INVERT_TURN_DIR = False

LEG1_MM = 480.0
LEG2_MM = 560.0
SPEED_CRUISE = 65.0
START_SPEED = 30.0
ACCEL_PCT_PER_S = 250.0
MIN_SPEED = 18.0
DECEL_KP = 0.45
STOP_TOL_MM = 15.0

# PID Heading
HEADING_KP = 0.9
HEADING_KD = 0.08
STEER_MAX = 20.0

# PID Turn: D tinh theo don vi giay.
TURN_KP = 0.8
TURN_KD = 0.04
TURN_MIN = 12.0
TURN_MAX = 65.0
TURN_TOL_DEG = 1.5
TURN_STABLE_TICKS = 8

# Lift
LIFT_HOME = 0.0
LIFT_TRAVEL = 70.0
LIFT_GOAL_LOW = 290.0
LIFT_GOAL_MID = 290.0
LIFT_GOAL_HIGH = 355.0
LIFT_MIN = -5.0
LIFT_MAX = 400.0
LIFT_AUTO_SPEED = 55.0
LIFT_UP_RPM = 100.0
LIFT_DOWN_RPM = 150.0
LIFT_ACCEL = 8.0
DRIVER_LIFT_MIN = -35.0
DRIVER_LIFT_MAX = 650.0

# Field headings - Red Alliance
CHEO_ANGLE = 45.0
MID_CUP_ANGLE = 90.0
TO_ALLIANCE_GOAL_ANGLE = 135.0
WHITE_LINE_CUP_ANGLE = 180.0
HOME_ANGLE = 225.0

# Object detection
OBJ_MIN_MM = 20.0
OBJ_MAX_MM = 45.0
GOAL_STOP_MM = 100.0
CUP_STABLE_MS = 150
CUP_CHECK_TIMEOUT_MS = 350
CLAW_GRIP_MS = 150
CLAW_RELEASE_MS = 180

# Pneumatic: xac minh hai trang thai truoc khi thi.
CLAW_CLOSED = False
CLAW_OPEN = True

# Neu PORT3 nhin duoc Cup sau khi kep, co the bat True.
VERIFY_CUP_AFTER_GRIP = False

# Toggle Motor PORT15
TOGGLE_SPEED = 100.0
TOGGLE_AUTO_SPEED = 65.0
TOGGLE_AUTO_MS = 180
ENABLE_AUTO_TOGGLE = False

# Timing
AUTO_LIMIT_S = 14.5
ACTION_TURN_S = 1.8
ACTION_DRIVE_S = 2.2
ACTION_LIFT_S = 1.4
END_GUARD_S = 0.2
IMU_FAULT_DEG = 5.0
STALL_TIME_S = 0.35
STALL_MIN_MM = 3.0

# Driver
DRIVE_SPEED = 100.0
DRIVE_DEADBAND = 5.0

# Auto modes
AUTO_RED = 1
AUTO_BLUE = 2
AUTO_SAFE = 3
AUTO_TEST = 4
selected_auto = AUTO_RED
auto_running = False
auto_deadline = 0.0
phase_deadline = 0.0
phase_active = False
auto_error = ""

#===============================================================# 3. HÀM TOÁN HỌC & ĐIỀU KHIỂN MOTOR 
# Chuẩn hóa góc, tốc độ và điều kiện dừng
# Mỗi thao tác auto phải tuân thủ tgian trận đấu & tgian giới hạn của FSM
#===============================================================def clamp(value, low, high):
    return max(low, min(high, value))

def normalize_angle(angle):
    return angle % 360.0

def wrap180(angle):
    return (angle + 180.0) % 360.0 - 180.0

def now_sec():
    return brain.timer.time(SECONDS)

def auto_time_ok():
    if not auto_running:
        return False
    if now_sec() >= auto_deadline:
        return False
    if 'comp' in globals() and comp.is_field_control():
        return comp.is_enabled() and comp.is_autonomous()
    return True

def motion_time_ok():
    if not auto_time_ok():
        return False
    if phase_active and now_sec() >= phase_deadline:
        return False
    return True

def signed_motor(motor, power, stop_mode=BRAKE):
    power = clamp(power, -100.0, 100.0)
    if power > 0:
        motor.spin(FORWARD, power, PERCENT)
    elif power < 0:
        motor.spin(REVERSE, -power, PERCENT)
    else:
        motor.stop(stop_mode)

def set_drive(left, right, stop_mode=BRAKE):
    signed_motor(left_drive, left, stop_mode)
    signed_motor(right_drive, right, stop_mode)

def stop_drive(mode=BRAKE):
    left_drive.stop(mode)
    right_drive.stop(mode)

def emergency_stop():
    stop_drive(BRAKE)
    lift.stop(HOLD)
    toggle_motor.stop(HOLD)

def set_piston(state):
    global piston_state
    piston_state = bool(state)
    piston.set(piston_state)

def close_gripper():
    set_piston(CLAW_CLOSED)

def open_gripper():
    set_piston(CLAW_OPEN)

def wait_auto(ms):
    deadline = now_sec() + ms / 1000.0
    while now_sec() < deadline:
        if not motion_time_ok():
            return False
        wait(10, MSEC)
    return True

#===============================================================# 4. ĐỌC GÓC TỪ DUAL IMU
# Kết hợp hai IMU, phát hiện sai lệch góc trên 5°
# Nếu sai lệch nhỏ, lấy góc trung bình của hai IMU
# Nếu sai lệch lớn, ưu tiên cảm biến gần góc đọc trước đó hơn
# Nếu cả hai mất kết nối, báo lỗi để xử lý an toàn
#===============================================================
last_heading = 0.0
imu_fault = False
imu_available = False

def get_heading():
    global last_heading, imu_fault, imu_available
    a = front_inertial.heading(DEGREES) if front_inertial.installed() else None
    b = rear_inertial.heading(DEGREES) if rear_inertial.installed() else None

    if a is not None and b is not None:
        difference = wrap180(b - a)
        if abs(difference) <= IMU_FAULT_DEG:
            heading = normalize_angle(a + difference / 2.0)
            imu_fault = False
        else:
            imu_fault = True
            da = abs(wrap180(a - last_heading))
            db = abs(wrap180(b - last_heading))
            heading = a if da <= db else b
        imu_available = True
    elif a is not None:
        heading = a
        imu_fault = True
        imu_available = True
    elif b is not None:
        heading = b
        imu_fault = True
        imu_available = True
    else:
        heading = last_heading
        imu_fault = True
        imu_available = False

    last_heading = normalize_angle(heading)
    return last_heading

#===============================================================# 5. HỆ THỐNG ĐỊNH VỊ ODOMETRY 
# Ước lượng vị trí và hướng di chuyển của robot
# Đọc Rotation Sensor 
# tính quãng đường và cập nhật tọa độ X, Y mỗi 10 ms
#===============================================================
robot_x = 0.0
robot_y = 0.0
robot_heading = 0.0
last_odom_deg = 0.0
odom_started = False

def get_motor_drive_deg():
    return (left_drive.position(DEGREES) + right_drive.position(DEGREES)) / 2.0

def get_odom_deg():
    if ODOM_USE_BASE_ROTATION and base_rotation.installed():
        value = base_rotation.position(DEGREES)
    else:
        value = get_motor_drive_deg()
    return -value if INVERT_ODOM_DIR else value

def get_odom_scale():
    if ODOM_USE_BASE_ROTATION and base_rotation.installed():
        return MM_PER_ROT_DEG
    return MM_PER_MOTOR_DEG

def reset_odometry(x=0.0, y=0.0, heading=0.0):
    global robot_x, robot_y, robot_heading, last_odom_deg, last_heading
    heading = normalize_angle(heading)
    if front_inertial.installed():
        front_inertial.set_heading(heading, DEGREES)
    if rear_inertial.installed():
        rear_inertial.set_heading(heading, DEGREES)
    robot_x, robot_y, robot_heading = x, y, heading
    last_heading = heading
    last_odom_deg = get_odom_deg()

def odom_task():
    global robot_x, robot_y, robot_heading, last_odom_deg
    while True:
        heading = get_heading()
        current_deg = get_odom_deg()
        delta_mm = (current_deg - last_odom_deg) * get_odom_scale()
        last_odom_deg = current_deg
        delta_heading = wrap180(heading - robot_heading)
        middle = math.radians(robot_heading + delta_heading / 2.0)
        robot_x += delta_mm * math.sin(middle)
        robot_y += delta_mm * math.cos(middle)
        robot_heading = heading
        wait(10, MSEC)

def start_odometry():
    global odom_started
    if not odom_started:
        reset_odometry()
        Thread(odom_task)
        odom_started = True

#===============================================================# 6. BỘ ĐIỀU KHIỂN PID
# Điều khiển chính xác quãng đường và góc quay
# Tính sai số P, I, D và lọc thành phần đạo hàm, giảm rung lắc do nhiễu cảm biến
#===============================================================
class PIDController:
    def __init__(self, kp, ki, kd, limit=100.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.limit = limit
        self.integral = 0.0
        self.last_error = None
        self.filtered_d = 0.0

    def compute(self, error, dt):
        dt = max(dt, 0.005)
        p = self.kp * error
        if abs(error) < 35.0:
            self.integral = clamp(self.integral + error * dt, -30.0, 30.0)
        else:
            self.integral = 0.0
        i = self.ki * self.integral
        raw_d = 0.0 if self.last_error is None else (error - self.last_error) / dt
        self.filtered_d = 0.75 * self.filtered_d + 0.25 * raw_d
        self.last_error = error
        return clamp(p + i + self.kd * self.filtered_d, -self.limit, self.limit)

#==============================================================
# 7. CẢM BIẾN KHOẢNG CÁCH VÀ BUMPER
# Phát hiện Cup, Goal, tường và vật cản
# Đọc khoảng cách từ các Distance Sensor
# Trả về None nếu không phát hiện vật hoặc dữ liệu không hợp lệ
#===============================================================
def sensor_mm(sensor):
    if not sensor.installed() or not sensor.is_object_detected():
        return None
    d = sensor.object_distance(MM)
    return d if 20.0 <= d <= 2000.0 else None

def get_distance_front():
    return sensor_mm(front_distance)

def get_distance_rear():
    return sensor_mm(rear_distance)

def get_distance_left():
    return sensor_mm(left_distance)

def get_distance_right():
    return sensor_mm(right_distance)

def front_bumper_hit():
    return front_bumper_left.pressing() or front_bumper_right.pressing()

def rear_bumper_hit():
    return rear_bumper_left.pressing() or rear_bumper_right.pressing()

#===============================================================# 8. XÁC NHẬN CUP ỔN ĐỊNH TRONG 150 MS
# Tránh nhận nhầm cup do nhiễu cảm biến
# Kiểm tra cup liên tục trong khoảng 20 đến 45 mm
# Nếu mất tín hiệu, đặt lại bộ đếm thời gian xác nhận
#===============================================================def cup_detected_stable(stable_ms=CUP_STABLE_MS, timeout_ms=CUP_CHECK_TIMEOUT_MS):
    start = now_sec()
    stable_start = None
    while (now_sec() - start) * 1000.0 < timeout_ms and motion_time_ok():
        d = get_distance_front()
        valid = d is not None and OBJ_MIN_MM <= d <= OBJ_MAX_MM
        if valid:
            if stable_start is None:
                stable_start = now_sec()
            if (now_sec() - stable_start) * 1000.0 >= stable_ms:
                return True
        else:
            stable_start = None
        wait(10, MSEC)
    return False

#===============================================================# 9. PID TURN - ĐIỀU KHIỂN QUAY GÓC CHÍNH XÁC
# Quay robot đến góc heading mục tiêu
#  Sử dụng PD, bù ma sát và xác nhận góc ổn định
# Tự dừng nếu hết thời gian hoặc đạt góc yêu cầu
#===============================================================def turn_to_heading(target, timeout=ACTION_TURN_S):
    global auto_error
    if not imu_available:
        auto_error = "NO IMU"
        return False
    pid = PIDController(TURN_KP, 0.0, TURN_KD, TURN_MAX)
    start = now_sec()
    last = start
    stable = 0
    while now_sec() - start < timeout and motion_time_ok():
        current = now_sec()
        dt = max(0.005, current - last)
        last = current
        error = wrap180(target - get_heading())
        if abs(error) <= TURN_TOL_DEG:
            stop_drive()
            stable += 1
            if stable >= TURN_STABLE_TICKS:
                return True
        else:
            stable = 0
            power = pid.compute(error, dt)
            if abs(power) < TURN_MIN:
                power = TURN_MIN if error > 0 else -TURN_MIN
            if INVERT_TURN_DIR:
                power = -power
            set_drive(power, -power)
        wait(10, MSEC)
    stop_drive()
    auto_error = "TURN TIMEOUT"
    return False

#===============================================================# 10. ĐI THẲNG BẰNG PID, GIA TỐC VÀ CHỐNG KẸT
# Điều khiển robot đi đúng quãng đường
# Tăng tốc, giảm tốc và giữ hướng bằng PID
# Theo dõi Distance Rotation để phát hiện robot bị kẹt
# Dừng thao tác nếu vượt quá thời gian cho phép
#===============================================================def drive_distance(target_mm, heading, speed=SPEED_CRUISE, timeout=ACTION_DRIVE_S):
    global auto_error
    if abs(target_mm) <= STOP_TOL_MM:
        return True
    pid = PIDController(HEADING_KP, 0.0, HEADING_KD, STEER_MAX)
    start_deg = get_motor_drive_deg()
    start = now_sec()
    last = start
    speed_now = 0.0
    stable = 0
    checkpoint_deg = start_deg
    checkpoint_time = start

    while now_sec() - start < timeout and motion_time_ok():
        current = now_sec()
        dt = max(0.005, current - last)
        last = current
        encoder = get_motor_drive_deg()
        traveled = (encoder - start_deg) * MM_PER_MOTOR_DEG
        remaining = target_mm - traveled

        if abs(remaining) <= STOP_TOL_MM:
            stop_drive()
            stable += 1
            if stable >= 4:
                return True
            wait(10, MSEC)
            continue

        stable = 0
        direction = 1.0 if remaining > 0 else -1.0
        speed_now = min(speed, speed_now + ACCEL_PCT_PER_S * dt)
        decel_speed = abs(remaining) * DECEL_KP
        power = direction * clamp(min(speed_now, decel_speed), MIN_SPEED, speed)

        heading_err = wrap180(heading - get_heading())
        steer = pid.compute(heading_err, dt)
        if INVERT_TURN_DIR:
            steer = -steer
        set_drive(power + steer, power - steer)

        if current - checkpoint_time >= STALL_TIME_S:
            movement = abs(encoder - checkpoint_deg) * MM_PER_MOTOR_DEG
            if movement < STALL_MIN_MM:
                auto_error = "DRIVE STALL"
                stop_drive()
                return False
            checkpoint_deg = encoder
            checkpoint_time = current
        wait(10, MSEC)

    stop_drive()
    auto_error = "DRIVE TIMEOUT"
    return False

#===============================================================# 11. TIẾP CẬN VẬT THỂ BẰNG CẢM BIẾN KHOẢNG CÁCH
# Điều khiển robot tiếp cận Cup hoặc Goal
# Giữ hướng, giảm tốc khi đến gần vật thể
# Dừng khi đạt khoảng cách, hết thời gian hoặc bị kẹt
#===============================================================def drive_to_object(heading, stop_mm, speed=50.0, timeout=1.5, max_mm=560.0):
    global auto_error
    pid = PIDController(HEADING_KP, 0.0, HEADING_KD, STEER_MAX)
    start = now_sec()
    last = start
    start_deg = get_motor_drive_deg()
    checkpoint_deg = start_deg
    checkpoint_time = start

    while now_sec() - start < timeout and motion_time_ok():
        distance = get_distance_front()
        if distance is not None and distance <= stop_mm:
            stop_drive()
            return True

        encoder = get_motor_drive_deg()
        traveled = abs(encoder - start_deg) * MM_PER_MOTOR_DEG
        if traveled >= max_mm:
            break

        current = now_sec()
        dt = max(0.005, current - last)
        last = current
        remaining = distance - stop_mm if distance is not None else max_mm - traveled
        power = clamp(remaining * 0.4, 18.0, speed)
        error = wrap180(heading - get_heading())
        steer = pid.compute(error, dt)
        if INVERT_TURN_DIR:
            steer = -steer
        set_drive(power + steer, power - steer)

        if current - checkpoint_time >= STALL_TIME_S:
            movement = abs(encoder - checkpoint_deg) * MM_PER_MOTOR_DEG
            if movement < STALL_MIN_MM:
                auto_error = "APPROACH STALL"
                stop_drive()
                return False
            checkpoint_deg = encoder
            checkpoint_time = current
        wait(10, MSEC)

    stop_drive()
    auto_error = "OBJECT NOT FOUND"
    return False

#===============================================================# 12. ĐIỀU KHIỂN VỊ TRÍ  LIFT
# Nâng và hạ Lift đến góc mục tiêu
# Đọc Rotation Seénor, tính sai số góc & điều chỉnh tốc độ nâng hạ
# Giữ HOLD khi dừng
#===============================================================def get_lift_deg():
    if lift_rotation.installed():
        return lift_rotation.position(DEGREES)
    return lift1.position(DEGREES)

def lift_to(target, timeout=ACTION_LIFT_S):
    global auto_error
    target = clamp(target, LIFT_MIN, LIFT_MAX)
    start = now_sec()
    while now_sec() - start < timeout and motion_time_ok():
        error = target - get_lift_deg()
        if abs(error) <= 3.0:
            lift.stop(HOLD)
            return True
        power = clamp(abs(error) * 1.0, 18.0, LIFT_AUTO_SPEED)
        lift.spin(FORWARD if error > 0 else REVERSE, power, PERCENT)
        wait(10, MSEC)
    lift.stop(HOLD)
    auto_error = "LIFT TIMEOUT"
    return False

#===============================================================# 13. ĐIỀU KHIỂN PNEUMATIC CLAW VÀ TOGGLE MOTOR
# Xác nhận Cup trong 150 ms, chờ kẹp và thả theo thời gian.
# Toggle được điều khiển bằng Motor PORT15.
#===============================================================def capture_cup():
    stop_drive()
    if not cup_detected_stable():
        return False
    close_gripper()
    if not wait_auto(CLAW_GRIP_MS):
        return False
    if VERIFY_CUP_AFTER_GRIP:
        return cup_detected_stable(100, 250)
    return True

def release_cup():
    open_gripper()
    return wait_auto(CLAW_RELEASE_MS)

def flip_toggle():
    if not ENABLE_AUTO_TOGGLE:
        return True
    toggle_motor.spin(FORWARD, TOGGLE_AUTO_SPEED, PERCENT)
    result = wait_auto(TOGGLE_AUTO_MS)
    toggle_motor.stop(HOLD)
    return result

#===============================================================# 14. KHAI BÁO TRẠNG THÁI FSM VÀ GIỚI HẠN THỜI GIAN
# Quản lý các giai đoạn Autonomous
# Mỗi giai đoạn có thời gian tối đa riêng
# Nếu thao tác thất bại/ hết thời gian, FSM chuyển sang trạng thái khác
# để tránh robot bị kẹt
#===============================================================class AutoState:
    SCORE_PRELOAD = 1
    FLIP_TOGGLE = 2
    CAPTURE_CUP_2 = 3
    RETRY_CUP_2 = 4
    STACK_CUP_2 = 5
    CAPTURE_CUP_3 = 6
    RETRY_CUP_3 = 7
    STACK_CUP_3 = 8
    RETURN_HOME = 9
    DONE = 10
    FAILSAFE = 11

PHASE_LIMITS = {
    AutoState.SCORE_PRELOAD: 3.0,
    AutoState.FLIP_TOGGLE: 1.0,
    AutoState.CAPTURE_CUP_2: 2.2,
    AutoState.RETRY_CUP_2: 1.2,
    AutoState.STACK_CUP_2: 2.2,
    AutoState.CAPTURE_CUP_3: 2.2,
    AutoState.RETRY_CUP_3: 1.2,
    AutoState.STACK_CUP_3: 2.2,
    AutoState.RETURN_HOME: 1.8
}

current_auto_state = AutoState.SCORE_PRELOAD
retry_counter = 0

def set_phase(state):
    global current_auto_state, phase_deadline
    current_auto_state = state
    phase_deadline = min(now_sec() + PHASE_LIMITS.get(state, 0.3), auto_deadline)

def recover_phase(state):
    emergency_stop()
    if not auto_time_ok():
        return AutoState.DONE
    if state == AutoState.FLIP_TOGGLE:
        return AutoState.CAPTURE_CUP_2
    if state == AutoState.CAPTURE_CUP_2:
        return AutoState.RETRY_CUP_2
    if state == AutoState.CAPTURE_CUP_3:
        return AutoState.RETRY_CUP_3
    if state in (AutoState.RETRY_CUP_2, AutoState.RETRY_CUP_3):
        return AutoState.RETURN_HOME
    if state in (AutoState.STACK_CUP_2, AutoState.STACK_CUP_3):
        return AutoState.RETURN_HOME
    if state == AutoState.RETURN_HOME:
        return AutoState.DONE
    return AutoState.DONE

#===============================================================# 15. AUTONOMOUS FSM - LIÊN MINH ĐỎ
# 1. Ghi điểm vật phẩm xuất phát
# 2. Lật Toggle
# 3. Thu Cup thứ hai và xếp chồng
# 4. Thu Cup thứ ba và xếp chồng
# 5. Quay về vị trí kết thúc
# Mỗi giai đoạn có giới hạn thời gian và xử lý thất bại
#===============================================================def run_red_auto():
    global retry_counter, phase_active, auto_error
    retry_counter = 0
    phase_active = True
    auto_error = ""
    close_gripper()
    set_phase(AutoState.SCORE_PRELOAD)

    while auto_time_ok():
        state = current_auto_state
        if state in (AutoState.DONE, AutoState.FAILSAFE):
            break

        if not motion_time_ok():
            set_phase(recover_phase(state))
            continue

        next_state = AutoState.FAILSAFE

        # STATE 1: SCORE PRELOAD
        if state == AutoState.SCORE_PRELOAD:
            ok = turn_to_heading(CHEO_ANGLE, 0.8)
            if ok:
                ok = drive_to_object(CHEO_ANGLE, GOAL_STOP_MM, 55, 1.0, LEG2_MM)
            if ok:
                ok = lift_to(LIFT_GOAL_LOW, 0.8)
            if ok:
                ok = release_cup()
            next_state = AutoState.FLIP_TOGGLE if ok else recover_phase(state)

        # STATE 2: FLIP TOGGLE
        elif state == AutoState.FLIP_TOGGLE:
            ok = drive_distance(-150, CHEO_ANGLE, 55, 0.8)
            if ok:
                ok = flip_toggle()
            next_state = AutoState.CAPTURE_CUP_2 if ok else recover_phase(state)

        # STATE 3: CAPTURE CUP 2
        elif state == AutoState.CAPTURE_CUP_2:
            ok = turn_to_heading(MID_CUP_ANGLE, 0.8)
            if ok:
                ok = drive_to_object(MID_CUP_ANGLE, OBJ_MAX_MM, 50, 1.0, LEG1_MM)
            if ok:
                ok = capture_cup()
            next_state = AutoState.STACK_CUP_2 if ok else AutoState.RETRY_CUP_2

        # STATE 4: RETRY CUP 2
        elif state == AutoState.RETRY_CUP_2:
            retry_counter += 1
            ok = retry_counter <= 1
            if ok:
                ok = drive_distance(-100, MID_CUP_ANGLE, 40, 0.5)
            if ok:
                ok = turn_to_heading(MID_CUP_ANGLE + 10, 0.5)
            if ok:
                ok = drive_to_object(MID_CUP_ANGLE + 10, OBJ_MAX_MM, 35, 0.6, 200)
            if ok:
                ok = capture_cup()
            next_state = AutoState.STACK_CUP_2 if ok else AutoState.RETURN_HOME

        # STATE 5: STACK CUP 2
        elif state == AutoState.STACK_CUP_2:
            ok = turn_to_heading(TO_ALLIANCE_GOAL_ANGLE, 0.8)
            if ok:
                ok = drive_to_object(TO_ALLIANCE_GOAL_ANGLE, GOAL_STOP_MM, 50, 1.0, LEG2_MM)
            if ok:
                ok = lift_to(LIFT_GOAL_MID, 0.8)
            if ok:
                ok = release_cup()
            next_state = AutoState.CAPTURE_CUP_3 if ok else AutoState.RETURN_HOME

        # STATE 6: CAPTURE CUP 3
        elif state == AutoState.CAPTURE_CUP_3:
            ok = turn_to_heading(WHITE_LINE_CUP_ANGLE, 0.8)
            if ok:
                ok = drive_to_object(WHITE_LINE_CUP_ANGLE, OBJ_MAX_MM, 45, 1.0, LEG1_MM)
            if ok:
                ok = capture_cup()
            next_state = AutoState.STACK_CUP_3 if ok else AutoState.RETRY_CUP_3

        # STATE 7: RETRY CUP 3
        elif state == AutoState.RETRY_CUP_3:
            ok = drive_distance(-100, WHITE_LINE_CUP_ANGLE, 40, 0.5)
            if ok:
                ok = turn_to_heading(WHITE_LINE_CUP_ANGLE - 10, 0.5)
            if ok:
                ok = drive_to_object(WHITE_LINE_CUP_ANGLE - 10, OBJ_MAX_MM, 35, 0.6, 200)
            if ok:
                ok = capture_cup()
            next_state = AutoState.STACK_CUP_3 if ok else AutoState.RETURN_HOME

        # STATE 8: STACK CUP 3
        elif state == AutoState.STACK_CUP_3:
            ok = turn_to_heading(TO_ALLIANCE_GOAL_ANGLE, 0.8)
            if ok:
                ok = drive_to_object(TO_ALLIANCE_GOAL_ANGLE, GOAL_STOP_MM, 45, 1.0, LEG2_MM)
            if ok:
                ok = lift_to(LIFT_GOAL_HIGH, 0.8)
            if ok:
                ok = release_cup()
            next_state = AutoState.RETURN_HOME

        # STATE 9: RETURN HOME
        elif state == AutoState.RETURN_HOME:
            ok = lift_to(LIFT_HOME, 0.6)
            if ok:
                ok = turn_to_heading(HOME_ANGLE, 0.6)
            if ok:
                drive_distance(200, HOME_ANGLE, 45, 0.6)
            next_state = AutoState.DONE

        else:
            next_state = AutoState.FAILSAFE

        if next_state != AutoState.DONE and not motion_time_ok():
            next_state = recover_phase(state)
        set_phase(next_state)
        wait(10, MSEC)

    phase_active = False
    emergency_stop()

#===============================================================# 16. SAFE AUTO VA TEST AUTO(
# Kiểm tra Drive, Heading, PID Turn và Odometry
# Safe Auto chạy một quãng đường ngắn
# Test Auto thực hiện đường đi có đoạn thẳng và góc quay
# Không kích hoạt cơ cấu thả Cup hoặc Toggle
#===============================================================# có hay ko cx đc

def run_safe_auto():
    heading = get_heading()
    drive_distance(300, heading, 40, 2.0)
    emergency_stop()

def run_test_auto():
    reset_odometry(0, 0, 0)
    ok = drive_distance(300, 0, 40, 2.0)
    if ok:
        ok = turn_to_heading(90, 1.8)
    if ok:
        drive_distance(300, 90, 40, 2.0)
    emergency_stop()

#===============================================================# 17. BRAIN MENU VÀ HIỂN THỊ THÔNG SỐ 
# Chọn Red Auto, Blue Auto, Safe Auto hoặc Test Auto
# Chạm màn hình Brain để chọn chế độ
# Hiển thị Heading, tọa độ X/Y, góc Lift và trạng thái FSM
#===============================================================def draw_menu():
    brain.screen.clear_screen()
    modes = [
        (AUTO_RED, 10, 10, "1. RED AUTO", Color.RED),
        (AUTO_BLUE, 245, 10, "2. BLUE", Color.BLUE),
        (AUTO_SAFE, 10, 100, "3. SAFE AUTO", Color.GREEN),
        (AUTO_TEST, 245, 100, "4. TEST AUTO", Color.ORANGE)
    ]
    for mode_id, x, y, label, color in modes:
        brain.screen.set_fill_color(color if selected_auto == mode_id else Color.BLACK)
        brain.screen.set_pen_color(Color.WHITE if selected_auto == mode_id else color)
        brain.screen.draw_rectangle(x, y, 225, 80)
        brain.screen.set_font(FontType.MONO20)
        brain.screen.print_at(label, x=x + 12, y=y + 47)

def brain_menu_task():
    global selected_auto
    draw_menu()
    previous_press = False
    previous_mode = selected_auto
    while True:
        if not auto_running:
            pressing = brain.screen.pressing()
            if pressing and not previous_press:
                x, y = brain.screen.x_position(), brain.screen.y_position()
                if 10 <= x <= 235 and 10 <= y <= 90:
                    selected_auto = AUTO_RED
                elif 245 <= x <= 470 and 10 <= y <= 90:
                    selected_auto = AUTO_BLUE
                elif 10 <= x <= 235 and 100 <= y <= 180:
                    selected_auto = AUTO_SAFE
                elif 245 <= x <= 470 and 100 <= y <= 180:
                    selected_auto = AUTO_TEST
            previous_press = pressing

        if selected_auto != previous_mode:
            draw_menu()
            previous_mode = selected_auto

        brain.screen.set_fill_color(Color.BLACK)
        brain.screen.set_pen_color(Color.WHITE)
        brain.screen.draw_rectangle(0, 193, 480, 47)
        brain.screen.set_font(FontType.MONO15)
        info = "H:{:.0f} X:{:.0f} Y:{:.0f} L:{:.0f} S:{}".format(
            get_heading(), robot_x, robot_y, get_lift_deg(), current_auto_state
        )
        brain.screen.print_at(info, x=8, y=219)
        wait(100, MSEC)

#===============================================================# 18. CHUẨN BỊ TRƯỚC TRẬN ĐẤU VÀ CHẠY AUTONOMOUS
# Hiệu chuẩn hai IMU, đặt lại Encoder và Odometry
# Khởi động màn hình chọn chế độ và giới hạn Auto 14,5 giây
#===============================================================def pre_auton():
    if front_inertial.installed():
        front_inertial.calibrate()
    if rear_inertial.installed():
        rear_inertial.calibrate()
    while ((front_inertial.installed() and front_inertial.is_calibrating()) or
           (rear_inertial.installed() and rear_inertial.is_calibrating())):
        wait(20, MSEC)

    left_drive.reset_position()
    right_drive.reset_position()
    lift1.reset_position()
    lift2.reset_position()
    if base_rotation.installed():
        base_rotation.set_position(0, DEGREES)
    if lift_rotation.installed():
        lift_rotation.set_position(0, DEGREES)
    start_odometry()
    reset_odometry()
    Thread(brain_menu_task)

def run_autonomous():
    global auto_running, auto_deadline, phase_active, auto_error
    auto_running = True
    phase_active = False
    auto_error = ""
    auto_deadline = now_sec() + AUTO_LIMIT_S
    left_drive.set_stopping(BRAKE)
    right_drive.set_stopping(BRAKE)
    lift.set_stopping(HOLD)

    try:
        reset_odometry()
        if selected_auto == AUTO_RED:
            run_red_auto()
        elif selected_auto == AUTO_SAFE:
            run_safe_auto()
        elif selected_auto == AUTO_TEST:
            run_test_auto()
        else:
            auto_error = "BLUE NOT CONFIGURED"
    finally:
        phase_active = False
        emergency_stop()
        auto_running = False

#===============================================================# 19. DRIVER CONTROL
# Điều khiển di chuyển, Lift, Claw và Toggle.
# Axis 3: Tiến/ lùi
# Axis 4: Rẽ trái/ phải
# R1/R2: Nâng/ hạ Lift
# X: Đóng/ mở kẹp khí nén
# L1/L2: Quay Toggle thuận/ ngược
# Down: Chạy thử Auto khi không kết nối Field Control
#===============================================================def driver_control():
    left_drive.set_stopping(COAST)
    right_drive.set_stopping(COAST)
    lift.set_stopping(HOLD)

    lift_speed = 0.0
    x_prev = controller.buttonX.pressing()
    down_prev = controller.buttonDown.pressing()

    while True:
        down = controller.buttonDown.pressing()
        if down and not down_prev and not auto_running and not comp.is_field_control():
            run_autonomous()
            left_drive.set_stopping(COAST)
            right_drive.set_stopping(COAST)
            lift_speed = 0.0
            x_prev = controller.buttonX.pressing()
        down_prev = down

        forward = controller.axis3.position()
        turn = controller.axis4.position()
        if abs(forward) < DRIVE_DEADBAND:
            forward = 0
        if abs(turn) < DRIVE_DEADBAND:
            turn = 0

        left_power = forward + turn
        right_power = forward - turn
        scale = max(100.0, abs(left_power), abs(right_power))
        set_drive(left_power * DRIVE_SPEED / scale,
                  right_power * DRIVE_SPEED / scale, COAST)

        lift_position = get_lift_deg()
        target = 0.0
        if controller.buttonR1.pressing() and lift_position < DRIVER_LIFT_MAX:
            target = LIFT_UP_RPM
        elif controller.buttonR2.pressing() and lift_position > DRIVER_LIFT_MIN:
            target = -LIFT_DOWN_RPM

        if target == 0 or (target > 0 > lift_speed) or (target < 0 < lift_speed):
            lift_speed = 0.0
        elif lift_speed < target:
            lift_speed = min(lift_speed + LIFT_ACCEL, target)
        elif lift_speed > target:
            lift_speed = max(lift_speed - LIFT_ACCEL, target)

        if lift_speed > 1:
            lift.spin(FORWARD, lift_speed, RPM)
        elif lift_speed < -1:
            lift.spin(REVERSE, abs(lift_speed), RPM)
        else:
            lift.stop(HOLD)

        x = controller.buttonX.pressing()
        if x and not x_prev:
            set_piston(not piston_state)
        x_prev = x

        if controller.buttonL1.pressing():
            toggle_motor.spin(FORWARD, TOGGLE_SPEED, PERCENT)
        elif controller.buttonL2.pressing():
            toggle_motor.spin(REVERSE, TOGGLE_SPEED, PERCENT)
        else:
            toggle_motor.stop(HOLD)
        wait(20, MSEC)

#===============================================================# 20. ĐĂNG KÝ VEX COMPETITION
# Tự động kích hoạt Autonomous và Driver Control
# theo tín hiệu từ hệ thống điều khiển sân đấu
#===============================================================pre_auton()
comp = Competition(driver_control, run_autonomous)
