class PIDController:
    def __init__(self, kp=0.0, ki=0.0, Tt=None, ti=0.0, kd=0.0, ff=0.0, max_output=5.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.ff = ff # remove this later(?)

        self.max_output = max_output

        self.Tt = Tt
        if self.Tt is None:
            self.Tt = kp / ki if ki != 0 else None
        self.ti = ti

        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, setpoint, current, dt, current_dot=None):
        error = setpoint - current

        # 1. Calculate the current integral area and add it to the running total
        # Integral has units of error * seconds (e.g. m*s)
        # The integral contribution to the output is ki * integral

        # Reduce integral if opposing error
        if self.ti > 0.0 and self.integral * error < 0:
            # Forget outdated integral compensation
            self.integral *= 10 ** (-dt / self.ti)
        integral_area = error * dt

        # 2. Calculate the derivative
        if current_dot is not None:
            derivative = -current_dot
        else:
            derivative = (error - self.prev_error) / dt if dt > 0 else 0.0

        self.prev_error = error

        # 3. Calculate the unconstrained PID output
        output_unclamped = (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
            + self.ff
        )

        # 4. Apply output saturation
        output = max(-self.max_output,
                     min(self.max_output, output_unclamped))

        # 5. Back-calculation anti-windup
        if dt > 0.0:
            if self.Tt is not None and self.Tt > 0:
                anti_windup = (
                    (output - output_unclamped) / self.Tt
                ) / self.ki if self.ki != 0 else 0.0

                self.integral += (
                    integral_area + anti_windup * dt
                )
            else:
                self.integral += integral_area

        return output
