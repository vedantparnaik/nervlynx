"""Line follower: steer to keep the centre IR sensor over the line.

Three sensors: left, centre, right — each publishes True when over the line (dark surface).
The weighted error drives a P-controller for steering; linear speed drops when turning hard.
"""

from nervlynx import node


@node(
    inputs=["ir.left", "ir.centre", "ir.right"],
    outputs="cmd.drive",
    rate_hz=20,
    max_age_s=0.3,
)
def follow_line(
    left,
    centre,
    right,
    *,
    cruise=0.35,
    turn_gain=0.7,
    speed_drop=0.5,
):
    l = float(left.get("on_line", False))
    c = float(centre.get("on_line", False))
    r = float(right.get("on_line", False))

    # Weighted position error: -1 (hard left) to +1 (hard right)
    # positive = line is to the right → turn right (positive angular)
    error = (r - l) * 0.5
    if not l and not c and not r:
        # Lost the line: spin slowly to search
        return {"linear": 0.0, "angular": 0.3}

    angular = turn_gain * error
    linear = cruise * (1.0 - speed_drop * abs(error))
    return {"linear": round(linear, 3), "angular": round(angular, 3)}
