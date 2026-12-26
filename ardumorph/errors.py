"""The error of a specification. It has its own file because spec.py and frames.py both need it, and spec.py imports frames.py."""


class SpecError(ValueError):
    """The airframe specification has a missing or wrong value."""
