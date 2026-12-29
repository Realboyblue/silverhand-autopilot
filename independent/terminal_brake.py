"""Brake-only approach after pin loss, plus an explicit parked neutral check."""
from math import dist, hypot


def permitted(goal,here,planar):
    return (any(goal) and dist(goal,here)<6 and abs(goal[2]-here[2])<2
            and planar<8)


def parked(goal,here,planar):
    """Stricter than the approach lease. Always use the original pin."""
    return (any(goal) and 0<=planar<.05 and abs(goal[2]-here[2])<=2
            and hypot(goal[0]-here[0],goal[1]-here[1])<=4)


def braking(forward,elapsed,neutral=False):
    # A still-authorized brake must not expire solely because the marker
    # vanished three seconds ago. Freshness and revocation belong to the
    # caller, which must verify parked() before allowing tagged neutral.
    if neutral:
        return 0,0,0,0
    return (0,0,0,1) if forward<3.6 else (0,0,.72,0)
