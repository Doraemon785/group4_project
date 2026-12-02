from pathlib import Path
from runpy import run_path
from lifecycle_msgs.msg import State, Transition

activate = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_localization_startup.py'))['activate']


def test_transitions_reconciled_when_replies_are_lost_or_delayed():
    states = iter([None, State.PRIMARY_STATE_UNCONFIGURED, State.TRANSITION_STATE_CONFIGURING,
                   State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE])
    requests = []
    activate(lambda: next(states), requests.append, pause=lambda _: None)
    assert requests == [Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE]


def test_transition_not_applied_can_be_retried():
    states = iter([State.PRIMARY_STATE_INACTIVE, None,
                   State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE])
    requests = []
    activate(lambda: next(states), requests.append, pause=lambda _: None)
    assert requests == [Transition.TRANSITION_ACTIVATE, Transition.TRANSITION_ACTIVATE]
