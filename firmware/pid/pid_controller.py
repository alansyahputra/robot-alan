class PIDController:
    def __init__(self, kp, ki, kd, setpoint):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint

        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, measurement, dt):
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = self.setpoint - measurement

        self.integral += error * dt

        derivative = (error - self.previous_error) / dt

        output = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )

        # Membatasi output PID antara -100 sampai 100
        output = max(-100, min(100, output))

        self.previous_error = error

        return output


if __name__ == "__main__":
    pid = PIDController(
        kp=1.0,
        ki=0.1,
        kd=0.05,
        setpoint=100
    )

    measurement = 80
    output = pid.compute(measurement, 0.1)

    print("PID Controller - Robot Motor")
    print("Setpoint:", pid.setpoint)
    print("Measurement:", measurement)
    print("Output:", output)
