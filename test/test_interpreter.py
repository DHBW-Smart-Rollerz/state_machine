"""Tests that outer transitions win over inner ones, see HarelInterpreter."""

from types import SimpleNamespace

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


def run(
    outer: str, inner: str, *, a: bool = False, b: bool = False
) -> HarelInterpreter:
    """Enter INNER, then change the guards, send 'go' and take a single step.

    Only one step, because the outer transition would still fire in the next one and
    hide that the inner one was taken first.
    """
    chart = import_from_yaml(CHART.format(outer=outer, inner=inner))
    flags = SimpleNamespace(a=False, b=False)
    interpreter = HarelInterpreter(chart, initial_context={"flags": flags})
    interpreter.execute()
    assert "INNER" in interpreter.configuration

    flags.a, flags.b = a, b
    interpreter.queue("go")
    interpreter.execute_once()
    return interpreter


@pytest.mark.parametrize(
    ("outer", "inner"),
    [
        pytest.param("event: go", "event: go", id="both with an event"),
        pytest.param("guard: flags.a", "guard: flags.b", id="both with a guard"),
        pytest.param("event: go", "guard: flags.b", id="outer event, inner guard"),
        pytest.param("guard: flags.a", "event: go", id="outer guard, inner event"),
    ],
)
def test_outer_transition_wins(outer, inner):
    interpreter = run(outer, inner, a=True, b=True)
    assert "OUTER_WON" in interpreter.configuration


@pytest.mark.parametrize("inner", ["event: go", "guard: flags.b"])
def test_inner_transition_fires_if_outer_guard_is_false(inner):
    interpreter = run("guard: flags.a", inner, a=False, b=True)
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
                guard: flags.a
          - name: B
            transitions:
              - target: C
                event: go
          - name: C
    """)
    flags = SimpleNamespace(a=False)
    interpreter = HarelInterpreter(chart, initial_context={"flags": flags})
    interpreter.execute()
    flags.a = True
    interpreter.queue("go")
    interpreter.execute(max_steps=10)
    assert "C" in interpreter.configuration
