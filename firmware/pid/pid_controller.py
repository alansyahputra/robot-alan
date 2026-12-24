class PIDController:
    def __init__(self, kp, ki, kd, setpoint, output_limit=100):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limit = output_limit

        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, measurement, dt):
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")

        error = self.setpoint - measurement

        derivative = (error - self.previous_error) / dt

        # Menghitung integral sementara
        new_integral = self.integral + error * dt

        # Menghitung output PID
        output = (
            self.kp * error
            + self.ki * new_integral
            + self.kd * derivative
        )

        # Membatasi output dan mencegah integral windup
        if output > self.output_limit:
            output = self.output_limit
        elif output < -self.output_limit:
            output = -self.output_limit
        else:
            self.integral = new_integral

        self.previous_error = error

        return output


if __name__ == "__main__":
    pid = PIDController(
        kp=1.0,
        ki=0.1,
        kd=0.05,
        setpoint=100,
        output_limit=100
    )

    measurement = 80
    output = pid.compute(measurement, 0.1)

    print("PID Controller - Robot Motor")
    print("Setpoint:", pid.setpoint)
    print("Measurement:", measurement)
    print("Output:", output)
    print("Integral:", pid.integral)
