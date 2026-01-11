from vex import *
import urandom
import math

brain = Brain()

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
mid_game = DigitalOut(brain.three_wire_port.e)
lowbrake = DigitalOut(brain.three_wire_port.f)
wait(30, MSEC)

def initializeRandomSeed():
    wait(100, MSEC)
    random = brain.battery.voltage(MV) + brain.battery.current(CurrentUnits.AMP) * 100 + brain.timer.system_high_res()
    urandom.seed(int(random))

initializeRandomSeed()

controller_1_left_shoulder_control_motors_stopped = True
controller_1_right_shoulder_control_motors_stopped = True
drivetrain_l_needs_to_be_stopped_controller_1 = False
drivetrain_r_needs_to_be_stopped_controller_1 = False
remote_control_code_enabled = True

def pre_auton():
    left_drive_smart.set_stopping(COAST)
    right_drive_smart.set_stopping(COAST)
    intake1.set_stopping(BRAKE)
    intake2.set_stopping(BRAKE)
    brakehigh1.set(False)
    mid_game.set(False)
    lowbrake.set(False)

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
                    left_assist_motor.stop()
                    drivetrain_l_needs_to_be_stopped_controller_1 = False
            else:
                drivetrain_l_needs_to_be_stopped_controller_1 = True

            if -5 < right_speed < 5:
                if drivetrain_r_needs_to_be_stopped_controller_1:
                    right_drive_smart.stop()
                    right_assist_motor.stop()
                    drivetrain_r_needs_to_be_stopped_controller_1 = False
            else:
                drivetrain_r_needs_to_be_stopped_controller_1 = True

            if drivetrain_l_needs_to_be_stopped_controller_1:
                left_drive_smart.set_velocity(left_speed, PERCENT)
                left_drive_smart.spin(FORWARD)
                # Động cơ trợ lực trái cùng chạy
                left_assist_motor.set_velocity(left_speed, PERCENT)
                left_assist_motor.spin(FORWARD)

            if drivetrain_r_needs_to_be_stopped_controller_1:
                right_drive_smart.set_velocity(right_speed, PERCENT)
                right_drive_smart.spin(FORWARD)
                # Động cơ trợ lực phải cùng chạy
                right_assist_motor.set_velocity(right_speed, PERCENT)
                right_assist_motor.spin(FORWARD)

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
def intake1_auto():
    intake1.set_velocity(100, PERCENT)
    intake1.spin(FORWARD)
    time.sleep(0.5)
def combo_intake_nguoc():
    intake1.set_velocity(100, PERCENT)
    intake2.set_velocity(100, PERCENT)
    intake1.spin(REVERSE)
    intake2.spin(FORWARD)
    time.sleep(0.5)
def auto_highbrake1():
    brakehigh1.set(True)
def auto_lowbrake():
    lowbrake.set(True)
def auto_midgame():
    mid_game.set(True)
def autonomous():
    auto_midgame()
    drivetrain.drive_for(FORWARD,10, DistanceUnits.CM, 40, PERCENT)

competition = Competition(drivercontrol, autonomous)
pre_auton()      