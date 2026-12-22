"""Line follower: steer to keep the centre IR sensor over the line.

Three sensors, left, centre, and right, each say whether they are over the line (dark
surface). The weighted error drives a P-controller for steering, and the robot slows down
while it steers. When every sensor loses the line, it turns towards the side it last saw it.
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
    state,
    cruise=0.35,
    turn_gain=0.7,
    speed_drop=0.5,
    search_turn=0.4,
):
    l, c, r = left["on_line"], centre["on_line"], right["on_line"]

    if not (l or c or r):
        # Lost the line: turn in place towards the side it was last seen on
        return {"linear": 0.0, "angular": search_turn * state.get("side", 1)}

    # Where the line is: +1 (left) to -1 (right). Positive angular turns left.
    error = (float(l) - float(r)) / (1 + float(c))
    if error:
        state["side"] = 1 if error > 0 else -1

    return {
        "linear": round(cruise * (1.0 - speed_drop * abs(error)), 3),
        "angular": round(turn_gain * error, 3),
    }
