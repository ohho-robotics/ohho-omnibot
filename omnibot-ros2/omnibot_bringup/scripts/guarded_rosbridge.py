#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""rosbridge_websocket with the rules in rosbridge_access.py.

Stock rosbridge accepts every origin. This patches its handler, then runs the
installed rosbridge_websocket program with the same ROS arguments.
"""

import os
import runpy
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ament_index_python.packages import get_package_prefix  # noqa: E402
import rosbridge_access  # noqa: E402
from rosbridge_server import RosbridgeWebSocket  # noqa: E402


def install_guard(handler, token, allow_native_lan):
    """Close refused connections before rosbridge sets up a session."""
    open_session = handler.open
    on_message = handler.on_message
    on_close = handler.on_close

    def guarded_open(self, *args, **kwargs):
        denied = rosbridge_access.refusal(
            self.request.headers.get("Origin"),
            self.request.remote_ip or "",
            self.request.uri,
            token,
            allow_native_lan=allow_native_lan,
        )
        self.ohho_refused = denied is not None
        if denied is not None:
            self.close(*denied)
            return None
        return open_session(self, *args, **kwargs)

    def guarded_message(self, message):
        if not self.ohho_refused:
            on_message(self, message)

    def guarded_close(self):
        if not self.ohho_refused:
            on_close(self)

    handler.open = guarded_open
    handler.on_message = guarded_message
    handler.on_close = guarded_close


def main():
    token = rosbridge_access.load_token()
    allow_native_lan = os.environ.get("OHHO_SIM_ALLOW_NATIVE_LAN") == "1"
    install_guard(RosbridgeWebSocket, token, allow_native_lan)
    print(f"Pairing code for browsers and other machines: {token}", flush=True)
    program = os.path.join(
        get_package_prefix("rosbridge_server"),
        "lib",
        "rosbridge_server",
        "rosbridge_websocket",
    )
    runpy.run_path(program, run_name="__main__")


if __name__ == "__main__":
    main()
