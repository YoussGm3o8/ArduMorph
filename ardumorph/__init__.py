"""ArduMorph: zero-shot PID tuning for ArduPilot 4.7 vehicles."""

from importlib.metadata import PackageNotFoundError, version

try:
    __version__ = version("ardumorph")
except PackageNotFoundError:
    __version__ = "0.1.0b1"
