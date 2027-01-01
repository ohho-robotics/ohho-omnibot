"""Xbox controller to base command. No ROS imports.

Shared by ``xbox_drive`` (behind ``cmd_vel_mux``) and by
``yahboom_controller_node`` (launches without a mux), so the controller feels
the same in both.

Axis layout as reported by joy on this robot (Xbox Series X, Linux hid-generic):
    0/1 left stick, 2/3 right stick, 4 LT, 5 RT, 6/7 D-pad.
    Triggers rest at +1.0 and read -1.0 when fully pressed.

The command uses the axes found by driving the real robot: ``linear.y`` is
forward/back and ``linear.x`` is sideways. The tablet and Nav2 use the ROS
convention (``linear.x`` forward). docs/pi-setup.md has the check for that.
"""

AXIS_LS_X = 0
AXIS_RS_X = 2
AXIS_RS_Y = 3
AXIS_LT = 4
AXIS_RT = 5
AXIS_DPAD_X = 6
AXIS_DPAD_Y = 7

BTN_A = 0  # beep
BTN_START = 7  # turbo

LIN_NORMAL = 0.07  # m/s
LIN_TURBO = 0.12
ANG_NORMAL = 0.25  # rad/s
ANG_TURBO = 0.5


def axis(axes, index):
    return float(axes[index]) if len(axes) > index else 0.0


def pressed(buttons, index):
    return len(buttons) > index and buttons[index] == 1


def at_rest(axes):
    """True when nothing is held. A trigger that has not reported yet reads 0."""
    return (
        axis(axes, AXIS_LT) >= 0.8
        and axis(axes, AXIS_RT) >= 0.8
        and all(abs(axis(axes, i)) <= 0.2 for i in range(4))
        and axis(axes, AXIS_DPAD_X) == 0.0
        and axis(axes, AXIS_DPAD_Y) == 0.0
    )


def command(axes, buttons):
    """Return ``(linear_x, linear_y, angular_z)`` for one controller reading."""
    turbo = pressed(buttons, BTN_START)
    lin = LIN_TURBO if turbo else LIN_NORMAL
    ang = ANG_TURBO if turbo else ANG_NORMAL

    # Triggers: (1 - raw) / 2 gives 0 at rest and 1 fully pressed.
    ahead = max(0.0, (1.0 - axis(axes, AXIS_RT)) / 2.0)
    back = max(0.0, (1.0 - axis(axes, AXIS_LT)) / 2.0)
    forward = ahead - back - axis(axes, AXIS_DPAD_Y) - axis(axes, AXIS_RS_Y)
    turn = -axis(axes, AXIS_RS_X) - axis(axes, AXIS_LS_X)
    return axis(axes, AXIS_DPAD_X) * lin, -forward * lin, turn * ang
