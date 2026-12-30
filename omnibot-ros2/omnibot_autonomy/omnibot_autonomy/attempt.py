"""One method doing one step. No ROS imports."""

from omnibot_autonomy.manager import Outcome


class Failed(Exception):
    """The method did not work. The text is shown to the person."""


class Attempt:
    """Runs ``steps``, a generator that yields while it works.

    ``on_error`` is called inside the ``except`` block of an error nobody
    planned for, so it can log the traceback. Such an error counts as a failed
    try: if it ended the node, nothing would hold the robot still.
    """

    def __init__(self, steps, on_error):
        self._steps = steps
        self._on_error = on_error

    def poll(self):
        try:
            next(self._steps)
        except StopIteration as done:
            return done.value
        except Failed as reason:
            return Outcome(False, str(reason))
        except Exception as error:  # noqa: BLE001 - see the class text
            self._on_error()
            return Outcome(False, f"internal error, {type(error).__name__}: {error}")
        return None

    def cancel(self):
        try:
            self._steps.close()
        except Exception:  # noqa: BLE001 - the part must still be held
            self._on_error()
