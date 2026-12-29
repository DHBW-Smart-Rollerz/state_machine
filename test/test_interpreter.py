"""Tests that outer transitions win over inner ones, see HarelInterpreter."""

import pytest
from sismic.io import import_from_yaml

from state_machine.logic.interpreter import HarelInterpreter

# OUTER contains INNER. Both can leave to a state of their own, so the state that is
# active afterwards shows which of the two transitions was taken.
CHART = """
statechart:
  name: priority
  root state:
    name: root
    initial: OUTER
    states:
      - name: OUTER
        initial: INNER
        transitions:
          - target: OUTER_WON
            {outer}
        states:
          - name: INNER
            transitions:
              - target: INNER_WON
                {inner}
          - name: INNER_WON
      - name: OUTER_WON
"""


def run(outer: str, inner: str, **context: bool) -> HarelInterpreter:
    """Enter INNER, then update the context, send 'go' and take a single step.

    Only one step, because the outer transition would still fire in the next one and
    hide that the inner one was taken first.
    """
    chart = import_from_yaml(CHART.format(outer=outer, inner=inner))
    interpreter = HarelInterpreter(chart, initial_context=dict.fromkeys(context, False))
    interpreter.execute()
    assert "INNER" in interpreter.configuration

    interpreter.context.update(context)
    interpreter.queue("go")
    interpreter.execute_once()
    return interpreter


@pytest.mark.parametrize(
    ("outer", "inner"),
    [
        pytest.param("event: go", "event: go", id="both with an event"),
        pytest.param("guard: a", "guard: b", id="both with a guard"),
        pytest.param("event: go", "guard: b", id="outer event, inner guard"),
        pytest.param("guard: a", "event: go", id="outer guard, inner event"),
    ],
)
def test_outer_transition_wins(outer, inner):
    interpreter = run(outer, inner, a=True, b=True)
    assert "OUTER_WON" in interpreter.configuration


@pytest.mark.parametrize("inner", ["event: go", "guard: b"])
def test_inner_transition_fires_if_outer_guard_is_false(inner):
    interpreter = run("guard: a", inner, a=False, b=True)
    assert "INNER_WON" in interpreter.configuration


def test_event_is_kept_while_a_guard_fires():
    """An event that has to wait for a guard stays in the queue and is not lost."""
    chart = import_from_yaml("""
    statechart:
      name: queue
      root state:
        name: root
        initial: A
        states:
          - name: A
            transitions:
              - target: B
                guard: ready
          - name: B
            transitions:
              - target: C
                event: go
          - name: C
    """)
    interpreter = HarelInterpreter(chart, initial_context={"ready": False})
    interpreter.execute()
    interpreter.context["ready"] = True
    interpreter.queue("go")
    interpreter.execute(max_steps=10)
    assert "C" in interpreter.configuration
