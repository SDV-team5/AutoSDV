"""Final challenge v2, slides 6–9, plus the instructor's obstacle clearance."""
import math

MIN_OBSTACLE_GAP = .50


def peak_points(average, peak):
    """Up to ten points for the measured peak, conditional on whole-segment average."""
    if average is None or peak is None or not math.isfinite(average) or not math.isfinite(peak):
        return 0.
    if average < 1. or peak < 2.:
        return 0.
    return min(10., 6.+4.*(peak-2.))


def turn_points(seconds, inside):
    """Conservative estimate counting each started ten seconds after 50 s."""
    if not inside or seconds is None or not math.isfinite(seconds) or seconds <= 0:
        return 0
    return max(0, 20-2*math.ceil(max(0., seconds-50.)/10.))
