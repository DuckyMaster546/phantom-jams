"""Phase 2: Multi-controller highway corridor simulator with lane cut-ins and cloud latency.

Moves beyond the idealized 30-car ring-road demo to test partial-penetration
autonomous vehicle (AV) wave damping under heterogeneous human drivers,
explicit lane cut-ins into enlarged AV buffer gaps, and delayed cloud
look-ahead advisories.
"""

from .controllers import ControllerConfig, CONTROLLER_NAMES
from .highway_env import CorridorConfig, SimResult, run_simulation

__all__ = [
    "ControllerConfig",
    "CONTROLLER_NAMES",
    "CorridorConfig",
    "SimResult",
    "run_simulation",
]
