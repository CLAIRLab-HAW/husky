"""Which command controller goes off so the next one can come on.

The command controllers of the arm claim the same command interfaces and therefore exclude one another: only one of
them may be active at a time.  ``ur_state_manager`` keeps them all loaded and switches between them, and
what it has to get right is the pair of sets it hands to ``switch_controller`` -- STRICT-ly, so a plan that activates
a second claimant is rejected as a whole and the arm keeps the hold target of the active controller.

Pure set arithmetic over controller names, so this module needs no ROS.  The broadcasters
(``joint_state_broadcaster``, ``io_and_status_controller``, ft/tcp/speed_scaling) claim no command interfaces, are
therefore not in the exclusive group, and are never touched by a plan.
"""

from __future__ import annotations

from collections.abc import Iterable
from typing import NamedTuple

#: Controller mode name ─▶ controller, the defaults for the a200.
DEFAULT_CONTROLLER_MODES = {
    "trajectory": "arm_0_joint_trajectory_controller",
    "freedrive": "freedrive_mode_controller",
    "forward_position": "forward_position_controller",
    "forward_velocity": "forward_velocity_controller",
    "passthrough": "passthrough_trajectory_controller",
}


class SwitchPlan(NamedTuple):
    """What to hand to ``switch_controller`` -- or why not to call it at all."""

    activate: tuple[str, ...]
    deactivate: tuple[str, ...]
    #: ``None`` when the plan may be carried out; otherwise the reason to answer the caller with.
    refusal: str | None

    @property
    def is_noop(self) -> bool:
        """Nothing to do: the controller mode's controller is already the only active one.  A refusal is no no-op."""
        return self.refusal is None and not self.activate and not self.deactivate


def build_controller_mode_map(
    controller_mode_names: Iterable[str], controller_mode_controllers: Iterable[str]
) -> tuple[dict[str, str], tuple[str, ...]]:
    """Turn the two parallel parameter arrays into the mapping plus the exclusive group.

    Zipping them without the length check would silently drop the trailing controller modes, and the node would answer
    ``Unknown controller mode`` for them from then on -- a configuration error that looks like a caller error.

    :raises ValueError: when the two lists differ in length, or a controller mode name or a controller repeats: a
        repeated name would keep only its last controller, and two names for one controller would be two names for one
        thing.
    """
    names = list(controller_mode_names)
    controllers = list(controller_mode_controllers)
    if len(names) != len(controllers):
        raise ValueError(
            "controller_mode_names and controller_mode_controllers must be the same length "
            f"({len(names)} vs {len(controllers)})"
        )
    for label, values in (("controller_mode_names", names), ("controller_mode_controllers", controllers)):
        repeated = sorted({v for v in values if values.count(v) > 1})
        if repeated:
            raise ValueError(f"{label} repeats {repeated}")
    return dict(zip(names, controllers)), tuple(controllers)


def plan_switch(
    mode: str,
    mode_to_controller: dict[str, str],
    exclusive: Iterable[str],
    active: Iterable[str],
    loaded: Iterable[str],
) -> SwitchPlan:
    """Plan the switch into the controller mode ``mode`` from the controllers currently active.

    ``active`` and ``loaded`` are what ``list_controllers`` reported; only members of ``exclusive`` are ever
    deactivated, so the broadcasters stay up.  A controller that is not loaded is refused BY NAME here: STRICT
    ``switch_controller`` would reject it too, but with an error that does not say which controller was missing.
    """
    controller = mode_to_controller.get(mode)
    if controller is None:
        return SwitchPlan((), (), f"Unknown controller mode '{mode}'")
    if controller not in set(loaded):
        return SwitchPlan(
            (), (), f"Controller '{controller}' is not loaded - load it first via arm_controllers.launch.py"
        )
    active = set(active)
    active_in_group = [c for c in exclusive if c in active]
    deactivate = tuple(c for c in active_in_group if c != controller)
    activate = () if controller in active_in_group else (controller,)
    return SwitchPlan(activate, deactivate, None)
