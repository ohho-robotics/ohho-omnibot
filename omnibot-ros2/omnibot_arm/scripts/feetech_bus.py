"""SO-101 servo bus on LeRobot 0.3.3. No ROS imports.

arm_driver_node reads and writes whole-arm dicts of raw ticks. LeRobot 0.3.3
moved FeetechMotorsBus to lerobot.motors.feetech, takes Motor objects, reads
or writes one motor per call (sync_read and sync_write take several), and
normalizes positions through a LeRobot calibration unless told not to. This
wrapper hides that. Home ticks stay in servo_offsets.py, so every position
here is a raw tick.

Tested with a fake bus only. Not run on hardware.
"""

SERVO_MODEL = "sts3215"
# LeRobot 0.3.3 always opens the port at this rate. It has no argument for it.
LEROBOT_BAUDRATE = 1000000
# Extra attempts for a torque write that a servo did not confirm.
TORQUE_RETRIES = 2


class ArmBusError(RuntimeError):
    """The real arm cannot be used. Never replaced by simulation."""


class FeetechArmBus:
    """One arm: read and write every joint by name, in raw ticks."""

    def __init__(self, port, joint_names, motor_ids, baudrate=LEROBOT_BAUDRATE):
        if int(baudrate) != LEROBOT_BAUDRATE:
            raise ArmBusError(
                f"baudrate {baudrate} is not supported: LeRobot 0.3.3 opens the "
                f"SO-101 bus at {LEROBOT_BAUDRATE}."
            )
        from lerobot.motors import Motor, MotorNormMode
        from lerobot.motors.feetech import FeetechMotorsBus

        # norm_mode is required but unused: every call passes normalize=False.
        self._bus = FeetechMotorsBus(
            port=port,
            motors={
                name: Motor(int(motor_id), SERVO_MODEL, MotorNormMode.DEGREES)
                for name, motor_id in zip(joint_names, motor_ids)
            },
        )

    def connect(self):
        """Open the port and check that all motors answer."""
        try:
            self._bus.connect()
        except Exception:
            # A failed motor check leaves the port open in 0.3.3.
            if self._bus.is_connected:
                self.disconnect()
            raise

    def read(self, register):
        """Return {joint name: raw value} for every motor."""
        return self._bus.sync_read(register, normalize=False)

    def write(self, register, values):
        """Write {joint name: raw value}."""
        self._bus.sync_write(register, values, normalize=False)
        if register == "Torque_Enable":
            self._confirm_torque(values)

    def _confirm_torque(self, values):
        """Repeat a torque write per motor, because sync_write gets no reply.

        Every motor is tried even when an earlier one does not answer.
        """
        failed = []
        for name, value in values.items():
            try:
                self._bus.write(
                    "Torque_Enable",
                    name,
                    value,
                    normalize=False,
                    num_retry=TORQUE_RETRIES,
                )
            except Exception as exc:
                failed.append(f"{name} ({exc})")
        if failed:
            raise ArmBusError("Torque_Enable not confirmed by " + ", ".join(failed))

    def disconnect(self):
        """Close the port. The caller has already set the torque it wants."""
        self._bus.disconnect(disable_torque=False)
