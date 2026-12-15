"""The verdict every status builder returns: a ``diagnostic_msgs`` level, a message, and whether it is out of
service rather than broken."""

from collections import namedtuple

OK, WARN, ERROR, STALE = 0, 1, 2, 3

# "INACTIVE" (out of service, grey in Cockpit) is NOT a diagnostic_msgs level, and a byte value of our own would confuse
# the aggregator's max() rollups and every other consumer (rqt_robot_monitor).  So the level stays OK plus the value
# 'display=inactive': a consumer that does not know it sees "OK" with a plain-text message, Cockpit paints it grey.
DISPLAY_KEY = "display"
DISPLAY_INACTIVE = "inactive"

Verdict = namedtuple("Verdict", "level message inactive", defaults=(False,))


def inactive(message):
    """Out of service, not an error -- see DISPLAY_INACTIVE."""
    return Verdict(OK, message, True)
