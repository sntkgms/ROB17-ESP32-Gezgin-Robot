import pytest
from robot_logic import RobotController, FakeMotor


def controller():
    c = RobotController(FakeMotor())
    c.connect(0)
    c.set_distance(80)
    return c


def test_initial_stop():
    c = RobotController()
    assert c.motor.direction == "S" and c.motor.pwm == 0


def test_forward():
    c=controller(); assert c.command(1,"F",10)
    assert c.motor.direction == "F"


def test_backward():
    c=controller(); c.command(1,"B",10)
    assert c.motor.direction == "B"


def test_left_right():
    c=controller(); c.command(1,"L",10); assert c.motor.direction == "L"
    c.command(2,"R",20); assert c.motor.direction == "R"


def test_stop_zero_pwm():
    c=controller(); c.command(1,"F",10); c.command(2,"S",20)
    assert (c.motor.direction,c.motor.pwm)==("S",0)


def test_obstacle_blocks_forward():
    c=controller(); c.set_distance(10); c.command(1,"F",10)
    assert c.motor.direction == "S"


def test_missing_measurement_blocks_forward():
    c=controller(); c.set_distance(None); c.command(1,"F",10)
    assert c.motor.direction == "S"


def test_obstacle_stops_moving():
    c=controller(); c.command(1,"F",10); c.set_distance(15)
    assert c.motor.direction == "S"


def test_timeout_at_500_ms():
    c=controller(); c.command(1,"F",10); c.tick(509)
    assert c.motor.direction == "F"
    c.tick(510); assert c.motor.direction == "S"


def test_heartbeat_extends_watchdog():
    c=controller(); c.command(1,"F",0); c.heartbeat(200,"F"); c.heartbeat(400,"F"); c.tick(550)
    assert c.motor.direction == "F"
    c.tick(900); assert c.motor.direction == "S"


def test_lost_stop_packet_caught_by_idle_heartbeat():
    c=controller(); c.command(1,"F",10)
    c.heartbeat(200,"S")
    assert c.motor.direction == "S"


def test_mismatched_heartbeat_does_not_keep_motion_alive():
    c=controller(); c.command(1,"F",10)
    assert not c.heartbeat(200,"B")
    c.tick(510)
    assert c.motor.direction == "S"


def test_disconnect_stops():
    c=controller(); c.command(1,"F",10); c.disconnect()
    assert c.motor.direction == "S"


def test_out_of_order_command_rejected():
    c=controller(); c.command(5,"S",20)
    assert not c.command(4,"F",30) and c.motor.direction=="S"


def test_invalid_command_rejected():
    c=controller(); assert not c.command(1,"X",10)
    assert c.motor.direction == "S"


def test_pwm_clamped():
    c=controller(); c.command(1,"F",10,pwm=999)
    assert c.motor.pwm == 255
    c.command(2,"B",20,pwm=-20)
    assert c.motor.pwm == 0
