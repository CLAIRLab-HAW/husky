"""How a status's values read: every value a string, as diagnostic_msgs wants, and 'unknown' where there is nothing to
say."""

UNKNOWN = "unknown"


def number(value, spec):
    """A number in ``spec``, or 'unknown'."""
    return UNKNOWN if value is None else format(value, spec)


def flag(value):
    """True/False ─▶ 'true'/'false', or 'unknown'."""
    return UNKNOWN if value is None else str(value).lower()


def text(value):
    return UNKNOWN if value is None else str(value)


def age_text(age):
    """An age in seconds, or 'never' for one that never started."""
    return "never" if age is None else f"{age:.2f}"
