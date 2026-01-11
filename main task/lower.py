from vex import *
import urandom
import math

brain = Brain()

# Cảm biến IMU/Gyro
inertial = Inertial(Ports.PORT4)

# Động cơ chính drivetrain
left_motor_a = Motor(Ports.PORT1, GearSetting.RATIO_18_1, False)
left_motor_b = Motor(Ports.PORT2, GearSetting.RATIO_18_1, False)
left_drive_smart = MotorGroup(left_motor_a, left_motor_b)

right_motor_a = Motor(Ports.PORT7, GearSetting.RATIO_18_1, True)
right_motor_b = Motor(Ports.PORT8, GearSetting.RATIO_18_1, True)
right_drive_smart = MotorGroup(right_motor_a, right_motor_b)

# Động cơ trợ lực (ngược chiều với động cơ chính)
left_assist_motor = Motor(Ports.PORT3, GearSetting.RATIO_18_1, True)  # Ngược chiều
right_assist_motor = Motor(Ports.PORT10, GearSetting.RATIO_18_1, False)  # Ngược chiều
   
drivetrain = DriveTrain(left_drive_smart, right_drive_smart, 319.19, 295, 40, MM, 1)

controller_1 = Controller(PRIMARY)

intake1 = Motor(Ports.PORT5, GearSetting.RATIO_6_1, False)
intake2 = Motor(Ports.PORT6, GearSetting.RATIO_6_1, False)

brakehigh1 = DigitalOut(brain.three_wire_port.d)
mid_game = DigitalOut(brain.three_wire_port.f)
lowbrake = DigitalOut(brain.three_wire_port.e)

wait(30, MSEC)

def initializeRandomSeed():
    wait(100, MSEC)
    random = brain.battery.voltage(MV) + brain.battery.current(CurrentUnits.AMP) * 100 + brain.timer.system_high_res()
    urandom.seed(int(random))

initializeRandomSeed()

# Hằng số IMU
IMU_HEADING_SIGN = 1.0  # Đổi thành -1 nếu heading ngược chiều
IMU_FORWARD_OFFSET_DEG = 0.0  # Góc offset khi robot hướng thẳng

controller_1_left_shoulder_control_motors_stopped = True
controller_1_right_shoulder_control_motors_stopped = True
drivetrain_l_needs_to_be_stopped_controller_1 = False
drivetrain_r_needs_to_be_stopped_controller_1 = False
remote_control_code_enabled = True

def calibrate_imu():
    """Hiệu chuẩn IMU sensor. Đảm bảo robot đứng yên khi gọi hàm này."""
    brain.screen.clear_screen()
    brain.screen.print("Calibrating IMU...")
    brain.screen.next_row()
    
    inertial.calibrate()
    
    while inertial.is_calibrating():
        wait(50, MSEC)
    
    brain.screen.print("IMU Ready!")
    wait(500, MSEC)

def pre_auton():
    left_drive_smart.set_stopping(COAST)
    right_drive_smart.set_stopping(COAST)
    intake1.set_stopping(BRAKE)
    intake2.set_stopping(BRAKE)
    brakehigh1.set(False)
    mid_game.set(False)
    lowbrake.set(False)
    
    # Hiệu chuẩn IMU
    calibrate_imu()

###############################
# Trợ giúp IMU + Encoder (Autonomous)
# - Encoder CHỈ đo quãng đường
# - IMU CHỈ giữ hướng (heading)
# - Có bọc góc [-180°, 180°]
# - Vòng lặp mặc định ~10ms (dt≈10ms)
###############################

def _wrap_angle_deg(angle: float) -> float:
    """Bọc góc về khoảng [-180°, 180°]."""
    a = (angle + 180.0) % 360.0 - 180.0
    return a


def _signed_heading() -> float:
    """Lấy heading từ IMU ở dạng [-180°, 180°]."""
    try:
        h = inertial.heading(DEGREES)  # 0..360
    except Exception:
        h = 0.0
    # Áp dụng offset và hướng dấu để trục X (intake) là chuẩn forward
    return _wrap_angle_deg(IMU_HEADING_SIGN * (h + IMU_FORWARD_OFFSET_DEG))


def imu_zero_forward():
    """Đặt heading hiện tại là 0° (intake hướng thẳng là 0)."""
    try:
        # Nếu thư viện hỗ trợ set heading, dùng để đặt zero mềm
        inertial.set_heading(0, DEGREES)
    except Exception:
        # Nếu không hỗ trợ, có thể giữ offset bằng cách sửa IMU_FORWARD_OFFSET_DEG trong code
        pass


def drive_cm_hold_heading(
    cm: float,
    base_speed: float = 50.0,
    heading_kp: float = 2.0,
    heading_kd: float = 0.0,
    max_correction: float = 40.0,
    dt_ms: int = 10,
    distance_tolerance_cm: float = 0.5,
    timeout_s: float = 8.0,
    # Hồ sơ tốc độ: 'fixed' (mặc định), 'inverse' (tỉ lệ nghịch), 'proportional' (tỉ lệ thuận)
    speed_mode: str = 'fixed',
    inv_k: float = 120.0,        # hệ số cho v ~ inv_k / remaining_cm
    kp_dist: float = 1.0,        # hệ số cho v ~ kp_dist * remaining_cm
    min_speed: float = 20.0,
    max_speed_dyn: float = 70.0,
):
    """Đi thẳng theo quãng đường (cm) dùng Encoder; giữ hướng bằng IMU.

    - Encoder: CHỈ dùng tích luỹ quãng đường (không cân bằng trái/phải)
    - IMU: giữ hướng bằng điều khiển P hoặc PD
    - Bọc góc trong [-180°, 180°] để tránh nhảy góc 0↔360

    Gợi ý tune:
    - Tăng `heading_kp` nếu robot bị drift; giảm nếu rung/dao động.
    - `heading_kd` nhỏ (0.1..0.3) để giảm vượt quá nếu cần.
    - `max_correction` giới hạn biên độ lái, đảm bảo tốc độ tiến là chính.

    Hồ sơ tốc độ:
    - speed_mode='fixed': dùng `base_speed` cố định
    - speed_mode='inverse': v ~ inv_k / remaining_cm (có kẹp [min_speed, max_speed_dyn])
    - speed_mode='proportional': v ~ kp_dist * remaining_cm (kẹp [min_speed, max_speed_dyn])
    """
    # Hệ số đổi từ cm sang độ encoder (theo code hiện tại ~3.6°/cm)
    DEG_PER_CM = 3.6

    # Xác định hướng di chuyển (tiến/lùi)
    forward = 1 if cm >= 0 else -1
    target_deg = abs(cm) * DEG_PER_CM
    tol_deg = max(1.0, distance_tolerance_cm * DEG_PER_CM)

    # Reset encoder (chỉ để đo quãng đường)
    left_drive_smart.reset_position()
    right_drive_smart.reset_position()

    # Giữ hướng mục tiêu theo heading ban đầu
    target_heading = _signed_heading()

    # Trạng thái PD cho giữ hướng
    prev_err = 0.0
    dt = max(0.001, dt_ms / 1000.0)

    # Run loop
    t_elapsed = 0.0
    while True:
        # Tiến độ quãng đường: dùng trung bình độ quay (tuyệt đối) 2 bên
        left_deg = abs(left_drive_smart.position(DEGREES))
        right_deg = abs(right_drive_smart.position(DEGREES))
        avg_deg = 0.5 * (left_deg + right_deg)

        remaining_deg = target_deg - avg_deg
        if remaining_deg <= tol_deg:
            break

        # Sửa lái theo sai số heading từ IMU
        current_heading = _signed_heading()
        err = _wrap_angle_deg(target_heading - current_heading)
        derr = (err - prev_err) / dt
        correction = heading_kp * err + heading_kd * derr
        prev_err = err

        # Giới hạn biên độ lái
        if correction > max_correction:
            correction = max_correction
        elif correction < -max_correction:
            correction = -max_correction

        # Tốc độ: ưu tiên giữ tốc độ tiến, lái bằng chênh lệch trái/phải
        remaining_cm = remaining_deg / DEG_PER_CM

        if speed_mode == 'inverse':
            # v ~ k / d, kẹp vùng an toàn để tránh v quá lớn khi d→0
            spd_dyn = inv_k / max(1.0, remaining_cm)
            spd = max(min_speed, min(max_speed_dyn, spd_dyn))
        elif speed_mode == 'proportional':
            # v ~ k * d, giảm dần tốc độ khi gần mục tiêu
            spd_dyn = kp_dist * remaining_cm
            spd = max(min_speed, min(max_speed_dyn, spd_dyn))
        else:
            # tốc độ cố định
            spd = max(0.0, min(100.0, float(base_speed)))

        if forward > 0:
            left_cmd = spd - correction
            right_cmd = spd + correction
            left_drive_smart.set_velocity(max(0.0, min(100.0, left_cmd)), PERCENT)
            right_drive_smart.set_velocity(max(0.0, min(100.0, right_cmd)), PERCENT)
            left_drive_smart.spin(FORWARD)
            right_drive_smart.spin(FORWARD)
        else:
            # Khi lùi: dấu lái đảo so với khi tiến
            left_cmd = spd + correction
            right_cmd = spd - correction
            left_drive_smart.set_velocity(max(0.0, min(100.0, left_cmd)), PERCENT)
            right_drive_smart.set_velocity(max(0.0, min(100.0, right_cmd)), PERCENT)

            left_drive_smart.spin(REVERSE)
            right_drive_smart.spin(REVERSE)

        wait(dt_ms, MSEC)
        t_elapsed += dt
        if timeout_s is not None and t_elapsed >= timeout_s:
            break

    left_drive_smart.stop()
    right_drive_smart.stop()


def turn_to_heading(
    target_heading: float,
    max_speed: float = 40.0,
    kp: float = 1.5,
    kd: float = 0.0,
    tol_deg: float = 1.0,
    dt_ms: int = 10,
    timeout_s: float = 3.0,
):
    """Quay tại chỗ đến `target_heading` tuyệt đối (độ, nên đặt trong [-180..180]).

    Dùng IMU (P/PD) và bọc góc để quay ổn định và lặp lại tốt.
    """
    dt = max(0.001, dt_ms / 1000.0)
    prev_err = 0.0
    t_elapsed = 0.0

    # Chuẩn hoá góc mục tiêu về [-180, 180]
    target_h = _wrap_angle_deg(target_heading)

    while True:
        current = _signed_heading()
        err = _wrap_angle_deg(target_h - current)
        if abs(err) <= max(0.1, tol_deg):
            break

        derr = (err - prev_err) / dt
        prev_err = err
        u = kp * err + kd * derr

        spd = max(0.0, min(100.0, float(max_speed)))
        # Đặt tốc độ vi sai theo dấu của sai số
        l = max(0.0, min(100.0, spd))
        r = max(0.0, min(100.0, spd))

        if u > 0:
            # Cần quay sang phải: trái tiến, phải lùi
            left_drive_smart.set_velocity(l, PERCENT)
            right_drive_smart.set_velocity(r, PERCENT)
            left_drive_smart.spin(FORWARD)
            right_drive_smart.spin(REVERSE)
        else:
            # Cần quay sang trái: trái lùi, phải tiến
            left_drive_smart.set_velocity(l, PERCENT)
            right_drive_smart.set_velocity(r, PERCENT)
            left_drive_smart.spin(REVERSE)
            right_drive_smart.spin(FORWARD)

        wait(dt_ms, MSEC)
        t_elapsed += dt
        if timeout_s is not None and t_elapsed >= timeout_s:
            break

    left_drive_smart.stop()
    right_drive_smart.stop()

def drivercontrol():
    global drivetrain_l_needs_to_be_stopped_controller_1
    global drivetrain_r_needs_to_be_stopped_controller_1
    global controller_1_left_shoulder_control_motors_stopped
    global controller_1_right_shoulder_control_motors_stopped

    while True:
        if remote_control_code_enabled:
            left_speed = controller_1.axis3.position() + controller_1.axis1.position()
            right_speed = controller_1.axis3.position() - controller_1.axis1.position()

            if -5 < left_speed < 5:
                if drivetrain_l_needs_to_be_stopped_controller_1:
                    left_drive_smart.stop()
                    drivetrain_l_needs_to_be_stopped_controller_1 = False
            else:
                drivetrain_l_needs_to_be_stopped_controller_1 = True

            if -5 < right_speed < 5:
                if drivetrain_r_needs_to_be_stopped_controller_1:
                    right_drive_smart.stop()
                    drivetrain_r_needs_to_be_stopped_controller_1 = False
            else:
                drivetrain_r_needs_to_be_stopped_controller_1 = True

            if drivetrain_l_needs_to_be_stopped_controller_1:
                left_drive_smart.set_velocity(left_speed, PERCENT)
                left_drive_smart.spin(FORWARD)

            if drivetrain_r_needs_to_be_stopped_controller_1:
                right_drive_smart.set_velocity(right_speed, PERCENT)
                right_drive_smart.spin(FORWARD)

            if controller_1.buttonL1.pressing():
                intake1.set_velocity(100, PERCENT)
                intake2.set_velocity(100, PERCENT)
                intake1.spin(REVERSE)
                intake2.spin(FORWARD)
                controller_1_left_shoulder_control_motors_stopped = False
                controller_1_right_shoulder_control_motors_stopped = False
            elif controller_1.buttonL2.pressing():
                intake1.set_velocity(100, PERCENT)
                intake2.set_velocity(100, PERCENT)
                intake1.spin(FORWARD)
                intake2.spin(REVERSE)
                controller_1_left_shoulder_control_motors_stopped = False
            else:
                if not controller_1_left_shoulder_control_motors_stopped:
                    intake1.stop()
                    intake2.stop()
                    controller_1_left_shoulder_control_motors_stopped = True

            if controller_1.buttonR1.pressing():
                intake1.set_velocity(100, PERCENT)
                intake1.spin(FORWARD)
                controller_1_right_shoulder_control_motors_stopped = False
            elif controller_1.buttonR2.pressing():
                intake1.set_velocity(100, PERCENT)
                intake1.spin(REVERSE)
                controller_1_right_shoulder_control_motors_stopped = False
            else:
                if not controller_1_right_shoulder_control_motors_stopped:
                    intake1.stop()
                    controller_1_right_shoulder_control_motors_stopped = True

            if controller_1.buttonA.pressing():
                brakehigh1.set(True)
            elif controller_1.buttonY.pressing():
                brakehigh1.set(False)

            if controller_1.buttonB.pressing():
                mid_game.set(True)
            elif controller_1.buttonX.pressing():
                mid_game.set(False)

            if controller_1.buttonUp.pressing():
                lowbrake.set(True)
            elif controller_1.buttonDown.pressing():
                lowbrake.set(False)

        wait(20, MSEC)
# auto intake hút vào 
def auto_intake1():
    intake1.spin(FORWARD,70)
    time.sleep(0.25)
    intake1.stop()
# auto outake
def outtake():
    intake2.spin(FORWARD,70)
    time.sleep(0.25)
    intake2.stop()
# auto ngươc lại đầu dưới 
def auto_intake_reverse1():
    intake1.spin(REVERSE,70)
    time.sleep(0.25)
    intake1.stop()
# auto ngược lại dầu trên 
def outtake_reverse():
    intake2.spin(REVERSE,70)
    time.sleep(0.25)
    intake2.stop()
# COMBOO hút lên 
def combo_intake():
    intake1.spin(FORWARD,70)
    intake2.spin(REVERSE,70)
    time.sleep(0.5)
    intake1.stop()
    intake2.stop()
# comboo hút dưới 
def combo_intake_nguoc():
    intake1.spin(REVERSE,70)
    intake2.spin(FORWARD,70)
    time.sleep(0.5)
    intake1.stop()
    intake2.stop()
# sừng 1 
def auto_highbrake1():
    brakehigh1.set(True)
# mid game 
def auto_midgame():
    mid_game.set(True)
# sừng 1 phá 
def auto_highbrake1_1():
    brakehigh1.set(False)
# mid game tắt 
def auto_midgame_1():
    mid_game.set(False)
# mở dưới 
def auto_lowbrake():
    lowbrake.set(True)
# đóng vào 
def auuto_lowbrake_1():
    lowbrake.set(False)
# PID đi thẳng kết hợp Gyro + Yaw
def di_thang_cm(cm, toc_do=50):
    # Reset encoder và lưu heading mục tiêu
    left_drive_smart.reset_position()
    right_drive_smart.reset_position()
    target_heading = _signed_heading()
    
    muc_tieu_do = cm * 3.6
    
    # PID constants
    kp_heading = 1.5  # P cho heading (Yaw)
    kd_gyro = 0.3     # D cho gyro rate
    prev_heading = target_heading
    
    while abs(left_drive_smart.position(DEGREES)) < muc_tieu_do:
        # Lấy heading hiện tại và tính sai số
        current_heading = _signed_heading()
        heading_error = _wrap_angle_deg(target_heading - current_heading)
        
        # Lấy tốc độ góc từ gyro (phản ứng nhanh)
        gyro_rate = inertial.gyro_rate(AxisType.ZAXIS, DPS)
        
        # Tính đạo hàm heading (chậm hơn nhưng ổn định)
        heading_derivative = _wrap_angle_deg(current_heading - prev_heading) / 0.01
        prev_heading = current_heading
        
        # Kết hợp: Heading cho ổn định lâu dài + Gyro cho phản ứng nhanh
        correction = kp_heading * heading_error - kd_gyro * gyro_rate
        
        # Giới hạn correction
        correction = max(-30, min(30, correction))
        
        # Áp dụng tốc độ với correction
        left_drive_smart.set_velocity(toc_do - correction, PERCENT)
        right_drive_smart.set_velocity(toc_do + correction, PERCENT)
        
        left_drive_smart.spin(FORWARD)
        right_drive_smart.spin(FORWARD)
        wait(10, MSEC)
    
    left_drive_smart.stop()
    right_drive_smart.stop()
# PID lùi kết hợp Gyro + Yaw
def lui_thang_cm(cm, toc_do=50):
    # Reset encoder và lưu heading mục tiêu
    left_drive_smart.reset_position()
    right_drive_smart.reset_position()
    target_heading = _signed_heading()
    
    muc_tieu_do = cm * 3.6
    
    # PID constants
    kp_heading = 1.5  # P cho heading (Yaw)
    kd_gyro = 0.3     # D cho gyro rate
    prev_heading = target_heading
    
    while abs(left_drive_smart.position(DEGREES)) < muc_tieu_do:
        # Lấy heading hiện tại và tính sai số
        current_heading = _signed_heading()
        heading_error = _wrap_angle_deg(target_heading - current_heading)
        
        # Lấy tốc độ góc từ gyro (phản ứng nhanh)
        gyro_rate = inertial.gyro_rate(AxisType.ZAXIS, DPS)
        
        # Tính đạo hàm heading (chậm hơn nhưng ổn định)
        heading_derivative = _wrap_angle_deg(current_heading - prev_heading) / 0.01
        prev_heading = current_heading
        
        # Kết hợp: Heading cho ổn định lâu dài + Gyro cho phản ứng nhanh
        # Khi lùi, correction ngược dấu
        correction = kp_heading * heading_error - kd_gyro * gyro_rate
        
        # Giới hạn correction
        correction = max(-30, min(30, correction))
        
        # Áp dụng tốc độ với correction (ngược với tiến)
        left_drive_smart.set_velocity(toc_do + correction, PERCENT)
        right_drive_smart.set_velocity(toc_do - correction, PERCENT)
        
        left_drive_smart.spin(REVERSE)
        right_drive_smart.spin(REVERSE)
        wait(10, MSEC)
    
    left_drive_smart.stop()
    right_drive_smart.stop()
# PID quay trái dùng IMU
def quay_trai_do(goc, toc_do=40):
    # Lấy heading hiện tại và tính heading mục tiêu
    current_heading = _signed_heading()
    target_heading = _wrap_angle_deg(current_heading - goc)
    
    # PID constants
    kp = 1.2
    kd = 0.1
    prev_error = 0
    tolerance = 1.0  # Dung sai 1 độ
    
    while True:
        current = _signed_heading()
        error = _wrap_angle_deg(target_heading - current)
        
        # Dừng khi đủ gần
        if abs(error) < tolerance:
            break
        
        # Tính PD
        derivative = error - prev_error
        correction = kp * error + kd * derivative
        prev_error = error
        
        # Giới hạn tốc độ
        speed = max(15, min(toc_do, abs(correction)))
        
        left_drive_smart.set_velocity(speed, PERCENT)
        right_drive_smart.set_velocity(speed, PERCENT)
        
        left_drive_smart.spin(REVERSE)
        right_drive_smart.spin(FORWARD)
        wait(10, MSEC)
    
    left_drive_smart.stop()
    right_drive_smart.stop()
# PID quay phải dùng IMU
def quay_phai_do(goc, toc_do=40):
    # Lấy heading hiện tại và tính heading mục tiêu
    current_heading = _signed_heading()
    target_heading = _wrap_angle_deg(current_heading + goc)
    
    # PID constants
    kp = 1.2
    kd = 0.1
    prev_error = 0
    tolerance = 1.0  # Dung sai 1 độ
    
    while True:
        current = _signed_heading()
        error = _wrap_angle_deg(target_heading - current)
        
        # Dừng khi đủ gần
        if abs(error) < tolerance:
            break
        
        # Tính PDf
        derivative = error - prev_error
        correction = kp * error + kd * derivative
        prev_error = error
        
        # Giới hạn tốc độ
        speed = max(15, min(toc_do, abs(correction)))
        
        left_drive_smart.set_velocity(speed, PERCENT)
        right_drive_smart.set_velocity(speed, PERCENT)
        
        left_drive_smart.spin(FORWARD)
        right_drive_smart.spin(REVERSE)
        wait(10, MSEC)
    
    left_drive_smart.stop()
    right_drive_smart.stop()
# main auto 4 bóng cột high+ 3 bóng cột thấp 
def autonomous():
    di_thang_cm(50,40)
    di_thang_cm(10,20)
    quay_phai_do(-15,50)
    di_thang_cm(20,20)
    lui_thang_cm(5,10)
competition = Competition(drivercontrol, autonomous)
pre_auton()    