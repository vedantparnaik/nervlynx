"""Drive forward at 0.2 m/s and stop while anything from -90 to 90 degrees is within 0.5 m."""

from nervlynx import node

TOP_SPEED_MPS = 0.22  # what 1.0 means to the `opencr` node


@node(inputs=["scan"], outputs="cmd.drive", rate_hz=10, max_age_s=0.5)
def stop_for_obstacles(scan, *, stop_m=0.5, speed_mps=0.2):
  ranges = scan["ranges_m"]
  quarter = len(ranges) // 4
  ahead = [r for r in ranges[:quarter] + ranges[-quarter:] if r is not None]
  blocked = not ahead or min(ahead) < stop_m
  return {"linear": 0.0 if blocked else speed_mps / TOP_SPEED_MPS, "angular": 0.0}
