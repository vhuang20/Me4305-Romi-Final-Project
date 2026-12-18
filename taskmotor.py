import time

PATCH_VERSION = "project-observer-feedback-v1"

class taskmotor:
    """Run motor response tests or continuous wheel-speed control."""

    S0_INIT = 0
    S1_COLLECT = 1
    S2_WAIT = 2
    S3_FOLLOW = 3

    def __init__(self, motor, enc, test_active, vel_list, time_list,pos_list, controller, battery_voltage,setpoint,eff_list, count, duration,line_setpoint,follow_active, measured_velocity=None, observer=None, observed_list=None):
        self.motor = motor
        self.encoder = enc
        self.test_active = test_active
        self.velocity_list = vel_list
        self.time_list = time_list
        self.position_list = pos_list

        self.state = self.S0_INIT
        self.sample_count = 0
        self.start_time = 0

        self.controller = controller
        self.battery_voltage = battery_voltage
        self.setpoint = setpoint
        self.count = count
        self.duration = duration
        self.effort = eff_list
        self.line_setpoint = line_setpoint
        self.follow_active = follow_active
        self.observer = observer
        self.use_observer_feedback = False  # Default original; select only at rest.
        self.observed_list = observed_list
        self.dt_min = 1e9
        self.dt_max = 0.0
        self.dt_sum = 0.0
        self.dt_count = 0
        self.last_estimate = 0.0
        self.measured_velocity = measured_velocity
        if self.measured_velocity is not None:
            self.measured_velocity.value = 0.0

    def run_trial(self):
        while True:
            if self.follow_active.value:
                if self.state != self.S3_FOLLOW:
                    self.motor.disable()
                    if self.use_observer_feedback and self.observer is None:
                        raise RuntimeError("Observer feedback selected without an observer")
                    self.controller.reset()
                    self.encoder.zero()
                    if self.observer is not None:
                        self.observer.reset(self.encoder.get_position())
                    if self.measured_velocity is not None:
                        self.measured_velocity.value = 0.0
                    self.test_active.value = False
                    self.state = self.S3_FOLLOW
                else:
                    self.encoder.update()
                    velocity = self.encoder.get_velocity()
                    if self.measured_velocity is not None:
                        self.measured_velocity.value = velocity
                    estimate = self.observer.velocity() if self.observer is not None else 0.0
                    voltage = self.controller.update(
                        self.line_setpoint.value,
                        estimate if self.use_observer_feedback else velocity,
                        self.encoder.dt
                    )
                    self.motor.enable()
                    voltage = self.apply_voltage(voltage)
                    if self.observer is not None:
                        self.last_estimate = self.observer.velocity()
                        self.observer.update(voltage, self.encoder.get_position())
                yield self.state
                continue

            if self.state == self.S3_FOLLOW:
                self.motor.disable()
                self.controller.reset()
                self.state = self.S2_WAIT

            if self.state == self.S1_COLLECT and not self.test_active.value:
                self.motor.disable()
                self.controller.reset()
                self.state = self.S2_WAIT

            if self.state == self.S0_INIT:

                self.motor.disable()
                self.controller.reset()
                self.encoder.zero()
                if self.observer is not None:
                    self.observer.reset(self.encoder.get_position())
                self.sample_count = 0
                self.count.value = 0
                self.start_time = time.ticks_us()
                self.state = self.S2_WAIT

            elif self.state == self.S1_COLLECT:
                if self.sample_count >= len(self.time_list.value):
                    self.motor.disable()
                    self.controller.reset()
                    raise RuntimeError("Response buffer full; increase MAX_SAMPLES")
                self.encoder.update()
                # Read each converted signal once; share it across control/logging.
                velocity = self.encoder.get_velocity()
                position = self.encoder.get_position()
                if self.measured_velocity is not None:
                    self.measured_velocity.value = velocity
                elapsed = time.ticks_diff(self.encoder.prev_time, self.start_time) / 1_000_000
                reference = self.setpoint.value
                estimate = self.observer.velocity() if self.observer is not None else 0.0
                self.last_estimate = estimate
                self.dt_min = min(self.dt_min, self.encoder.dt)
                self.dt_max = max(self.dt_max, self.encoder.dt)
                self.dt_sum += self.encoder.dt
                self.dt_count += 1

                voltage = self.controller.update(
                    reference, estimate if self.use_observer_feedback else velocity, self.encoder.dt
                )

                voltage = self.apply_voltage(voltage)
                effort = 100 * voltage / self.battery_voltage
                self.effort.value[self.sample_count] = effort
                self.time_list.value[self.sample_count] = elapsed
                self.position_list.value[self.sample_count] = position
                self.velocity_list.value[self.sample_count] = velocity
                if self.observed_list is not None:
                    self.observed_list.value[self.sample_count] = estimate
                # Current estimate is logged before predicting the next sample.
                if self.observer is not None:
                    self.observer.update(voltage, position)
                self.sample_count += 1
                self.count.value = self.sample_count
                if elapsed >= self.duration:
                    self.motor.disable()
                    self.controller.reset()
                    self.test_active.value = False
                    self.state = self.S2_WAIT

            elif self.state == self.S2_WAIT:

                self.motor.disable()
                self.controller.reset()
                if self.measured_velocity is not None:
                    self.measured_velocity.value = 0.0

                if self.test_active.value:
                    if self.use_observer_feedback and self.observer is None:
                        raise RuntimeError("Observer feedback selected without an observer")
                    self.encoder.zero()
                    if self.observer is not None:
                        self.observer.reset(self.encoder.get_position())
                    self.sample_count = 0
                    self.count.value = 0

                    self.motor.enable()
                    self.start_time = time.ticks_us()

                    voltage = self.controller.update(
                        self.setpoint.value, 0.0
                    )
                    voltage = self.apply_voltage(voltage)
                    self.dt_min = 1e9
                    self.dt_max = self.dt_sum = 0.0
                    self.dt_count = 0
                    # Record the assumed rest state at command application (k=0).
                    self.time_list.value[0] = 0.0
                    self.position_list.value[0] = self.encoder.get_position()
                    self.velocity_list.value[0] = 0.0
                    self.effort.value[0] = 100 * voltage / self.battery_voltage
                    if self.observed_list is not None:
                        self.observed_list.value[0] = self.observer.velocity()
                    self.sample_count = 1
                    self.count.value = 1
                    self.last_estimate = 0.0
                    # Do not omit the first applied command from the observer.
                    if self.observer is not None:
                        self.observer.update(voltage, self.encoder.get_position())
                    self.state = self.S1_COLLECT

            else:
                raise ValueError('Invalid state')

            yield self.state

    def apply_voltage(self, voltage):
        # The supplied motor driver does not clamp; do it here before conversion.
        limited = max(-self.battery_voltage, min(self.battery_voltage, voltage))
        duty = 100 * limited / self.battery_voltage
        self.motor.set_effort(duty)
        return duty * self.battery_voltage / 100
