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


if __name__ == "__main__":
    test_pid_output()
    print("PID test passed!")
