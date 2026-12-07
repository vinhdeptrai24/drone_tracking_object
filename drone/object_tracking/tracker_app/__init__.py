"""Portable single-object tracker for the drone (laptop first, Raspberry Pi later).

Run ``python run.py --source 2`` to start on the laptop, or ``--headless`` on the Pi.
"""

__all__ = [
    "camera",
    "guidance",
    "identity_guard",
    "kalman_tracker",
    "mavlink_out",
    "objecttracker",
    "recorder",
    "streamer",
]
