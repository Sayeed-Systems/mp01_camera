"""
Utility helpers for the MP-01 camera subsystem.
"""

import time


def monotonic_ms() -> float:
    """Return the current monotonic clock value in milliseconds."""
    return time.monotonic() * 1000.0


def elapsed_ms(start_monotonic: float) -> float:
    """Return elapsed time in milliseconds since start_monotonic."""
    return (time.monotonic() - start_monotonic) * 1000.0
