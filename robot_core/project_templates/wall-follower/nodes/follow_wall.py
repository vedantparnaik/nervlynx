"""Wall follower: maintain a fixed distance from the right wall using a PID controller.

Two HC-SR04 (or VL53L0X) sensors: `range.side` (pointing right) and `range.front`.
The side sensor runs the PD distance controller; the front sensor triggers obstacle avoidance.
"""

from nervlynx import node


@node(
    inputs=["range.side", "range.front"],
    outputs="cmd.drive",
    rate_hz=20,
    max_age_s=0.5,
)
def follow_wall(
    side,
    front,
    *,
    state,
    target_m=0.25,
    cruise=0.35,
    kp=1.2,
    kd=0.4,
    front_stop_m=0.35,
):
    side_d = side["distance_m"]
    front_d = front["distance_m"]

    # Obstacle in front: turn left in place
    if front_d < front_stop_m:
        state["prev_error"] = 0.0
        return {"linear": 0.0, "angular": 0.6}

    # PD controller: positive error → too far from wall → turn right (negative angular)
    error = side_d - target_m
    prev = state.get("prev_error", error)
    derivative = error - prev
    state["prev_error"] = error

    angular = -(kp * error + kd * derivative)
    angular = max(-1.0, min(1.0, angular))
    return {"linear": cruise, "angular": round(angular, 3)}
