import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from pid_controller import PIDController


def test_pid_output():
    pid = PIDController(
        kp=1.0,
        ki=0.1,
        kd=0.05,
        setpoint=100
    )

    output = pid.compute(80, 0.1)

    assert abs(output - 30.2) < 0.001
    assert abs(pid.integral - 2.0) < 0.001


def test_anti_windup():
    pid = PIDController(
        kp=10.0,
        ki=1.0,
        kd=0.0,
        setpoint=100,
        output_limit=100
    )

    output = pid.compute(0, 0.1)

    assert output == 100
    assert pid.integral == 0.0


if __name__ == "__main__":
    test_pid_output()
    test_anti_windup()

    print("PID output test passed!")
    print("Anti-Windup test passed!")
