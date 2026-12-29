"""Sismic interpreter with the transition priority of Harel statecharts."""

from sismic.interpreter import Interpreter
from sismic.model import Event, Transition


class HarelInterpreter(Interpreter):
    """Sismic interpreter in which outer transitions win over inner ones.

    Our charts are Harel statecharts: if a transition of an outer state and one of a
    state inside of it can fire at the same time, the outer one is taken. This is what
    lets the remote control interrupt every manoeuvre (AUTONOMOUS -> RC_MODE).

    Sismic does the opposite by default, and it also prefers transitions without an
    event over those with one. Therefore never use ``Interpreter`` directly.

    ``_select_transitions`` is an internal method of Sismic. It may change with every
    release, so the version is pinned in requirements.txt and the priority is covered
    by test/test_interpreter.py.
    """

    def _select_transitions(
        self,
        event: Event | None,
        states: set[str],
        *,
        eventless_first: bool = True,  # noqa: ARG002, required by Sismic
        inner_first: bool = True,  # noqa: ARG002, required by Sismic
    ) -> list[Transition]:
        """Select the transitions of the next step, from the outside in.

        Args:
            event: The next event in the queue, None if the queue is empty.
            states: Names of the active states.
            eventless_first: Ignored, the order is fixed by this class.
            inner_first: Ignored, the order is fixed by this class.

        Returns:
            The transitions to take, at most one per parallel region. If none of them
            has an event, Sismic keeps the event in the queue for the next step.
        """
        # Without an event only the transitions that consist of a guard are considered
        without_event = super()._select_transitions(None, states, inner_first=False)
        with_event = super()._select_transitions(
            event, states, eventless_first=False, inner_first=False
        )
        # A transition with an event that is further out also wins over guards. The
        # check for t.event is needed, because Sismic falls back to the transitions
        # without an event if no transition matches the event.
        inner = {t.source for t in without_event}
        for t in with_event:
            if t.event and inner & set(self._statechart.descendants_for(t.source)):
                return with_event
        # Otherwise as in Sismic: guards first, the event stays in the queue
        return without_event or with_event
