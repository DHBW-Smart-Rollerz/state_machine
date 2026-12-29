# Smarty State Machine

ROS 2 node (Jazzy, Python 3.12) for the model car Smarty of team DHBW Smart Rollerz,
CAuDri-Challenge (2026 rules, but Free Drive uses both lanes as in the 2027 rules).
The node replaces the old YASMIN state machine.

**Status:** Only `config/smarty.yaml` is finished, the complete driving logic as a statechart.
Everything else is written from scratch. The facts about topics and values were collected on
2026-12-28 from the old state machine (branch `jazzy`) and from `smarty_utils`, `tracking`,
`pathplanning` and `crossing-detection`.

## How we want to work

- **Small steps.** Build, test and briefly explain one part at a time, never the whole node at
  once: we have to understand the code and be able to defend it.
- **Ask, don't guess.** If a topic is missing or a behaviour is unclear, ask us or add a clearly
  marked placeholder.
- **Only the files from the folder structure below.** No viewers, helper scripts, examples or
  extra modules unless we ask for them.
- **Do not change `smarty.yaml`** unless we explicitly agree.
- **Everything in the repository is in English:** names, comments, docstrings, commits.
  Comments are detailed but skip the obvious. In the chat, answer in the language we write in.

## Architecture

One process, one thread, one tick every 20 ms (50 Hz):

1. **Store** (on every message): subscribers put data into `RawData` and decide nothing.
2. **Translate:** modules read the raw data. Something that happens once ("intersection
   detected") becomes an event, something that lasts ("left lane clear") a field in `sensors`.
3. **Decide:** Sismic processes events and fields according to `smarty.yaml`.
4. **Act:** the driving order of the state is turned into lane, speed and direction and is
   published together with indicator, light code and navigation target.

### Folder structure

```
state_machine/                  ROS package
├── config/
│   ├── smarty.yaml             statechart, finished
│   └── ros_params.yaml         topics, thresholds, speeds
├── launch/
│   └── state_machine.launch.py
├── state_machine/
│   ├── state_machine_node.py   timer, Sismic clock, runs steps 2 to 4
│   ├── input/
│   │   ├── subscribers.py      step 1: subscribers
│   │   ├── raw_data.py         step 1: latest data, dataclasses without ROS
│   │   ├── controls.py         step 2: remote control, buttons, gate, standstill
│   │   ├── environment.py      step 2: lane, signs, lines, obstacles, pedestrians
│   │   └── teams.py            step 2: messages from parking and navigation
│   ├── logic/
│   │   ├── interpreter.py      step 3: Sismic with priority for outer transitions
│   │   └── sensors.py          step 3: class Sensors, read by the guards
│   └── output/
│       ├── driving_orders.py   step 4: table order -> lane, speed, direction
│       └── output.py           step 4: methods called by the YAML, publishers
└── test/
```

- Data flows in one direction only: `input` → `logic` → `output`. The only thing going back is
  the list of active states, passed on by `state_machine_node.py`. `input` and `output` never
  import each other.
- ROS is used only in `state_machine_node.py`, `subscribers.py`, `teams.py` and `output.py`. Everything else
  can be tested without ROS.
- Every subfolder needs an `__init__.py`, otherwise `find_packages` does not install it.
- The mandatory files of the package template come on top (`package.xml`, `setup.py`,
  `setup.cfg`, `requirements.txt`, `resource/`, CI). Delete the example model and `models/`.

### One tick in `state_machine_node.py`

`Controls`, `Environment` and `Teams` share the same function:

```python
def tick(
    self, sensors: Sensors, active: set[str], time: float
) -> list[tuple[str, dict]]:
    """active: names of the active states, time: seconds. Sets fields, returns events."""
```

```python
def tick(self, time: float) -> None:
    active = set(self.sm.configuration)
    events = []
    for module in (self.controls, self.environment, self.teams):  # 2 Translate
        events += module.tick(self.sensors, active, time)
    self.sim_clock.time = time  # SimulatedClock
    for name, values in events:  # 3 Decide
        self.sm.queue(name, **values)
    self.sm.execute(max_steps=100)
    self.output.publish(self.sm.configuration)  # 4 Act
```

Never wait in `tick()` or in callbacks: no `time.sleep()`, no waiting loops.

## Sismic: outer transitions take priority (mandatory)

Our charts are Harel statecharts: if an outer and an inner transition can fire at the same time,
**the outer one always wins**. Example: the remote control (`AUTONOMOUS` → `RC_MODE`) beats every
transition inside `AUTONOMOUS`.

**Sismic does the opposite by default.** It also prefers transitions without an event over those
with one, even if the one with an event is further out. Therefore never use
`sismic.interpreter.Interpreter` directly, use this class (`logic/interpreter.py`):

```python
from sismic.interpreter import Interpreter
from sismic.model import Event, Transition


class HarelInterpreter(Interpreter):
    """Sismic interpreter in which outer transitions win over inner ones."""

    def _select_transitions(
        self,
        event: Event | None,
        states: set[str],
        *,
        eventless_first: bool = True,  # noqa: ARG002, required by Sismic
        inner_first: bool = True,  # noqa: ARG002, required by Sismic
    ) -> list[Transition]:
        """Select the transitions of the next step, from the outside in."""
        without_event = super()._select_transitions(None, states, inner_first=False)
        with_event = super()._select_transitions(
            event, states, eventless_first=False, inner_first=False
        )
        # A transition with an event that is further out also wins over guards
        inner = {t.source for t in without_event}
        for t in with_event:
            if t.event and inner & set(self._statechart.descendants_for(t.source)):
                return with_event
        # Otherwise as in Sismic: guards first, the event stays in the queue
        return without_event or with_event
```

- `_select_transitions` is an internal Sismic method. Pin the version to `sismic==1.6.14` and
  cover the priority with tests: both with an event, both with a guard, outer event and inner
  guard, outer guard false (then the inner one fires).
- `priority` in the YAML only decides between transitions of the **same** state.

Other things to know:

- The only link to the YAML is the name as text. Events without a matching transition are dropped
  **without an error message**, including typos. Add a test that every event we send exists in
  the statechart.
- `on entry` runs only once. Recalculate anything that changes continuously (speed while
  stopping, speed limit) from the driving order in every tick.
- `SimulatedClock` must not run backwards (`ValueError`). Relevant for looping rosbags.

## What `smarty.yaml` needs from outside

`initial_context` of the interpreter: `sensors`, `output` and `debug` (bool, if `True` the remote
control drives without a speed limit).

### `sensors` (`logic/sensors.py`)

| Field | Initial value | Meaning | Set by |
|---|---|---|---|
| `mode` | `None` | `free_drive`, `obstacle`, `mapping`, `navigation` | Controls |
| `remote_active` | `False` | remote control is taking over | Controls |
| `standstill_time` | `0.0` | seconds at standstill, `0.0` while driving | Controls |
| `lane` | `'right'` | lane that Smarty is **completely** in: `right`, `left`, otherwise `None` | Environment |
| `element` | `None` | next element ahead of or beside Smarty: `intersection`, `static_obstacle`, `dynamic_obstacle`, `barred_area`, `crosswalk`, `parking_zone` | Environment |
| `at_element` | `False` | Smarty is beside the element or already in it | Environment |
| `right_lane_clear` | `True` | right lane ahead of and beside Smarty is clear | Environment |
| `left_lane_clear` | `False` | true only once checked and clear | Environment |
| `no_oncoming_traffic` | `False` | true only once checked and clear | Environment |
| `on_expressway` | `False` | between the start and end sign | Environment |
| `no_passing` | `False` | solid centre line | Environment |
| `obstacle_ahead` | `False` | dynamic obstacle ahead of Smarty | Environment |
| `obstacle_has_priority` | `False` | at the intersection | Environment |
| `pedestrian_detected` | `False` | pedestrian at or on the crosswalk | Environment |
| `pedestrian_cleared` | `False` | pedestrian has left the crosswalk | Environment |
| `last_landmark` | `0` | highest known landmark ID | Teams |
| `distance` | `None` | mm from the front edge to the stop line, crosswalk, barred area or obstacle. Used only by the output, not by the YAML | Environment |
| `right_path`, `left_path` | `None` | centre of the lane as polynomial in metres, highest power first. Used only by the output, not by the YAML | Environment |

### Events

| Module | Events |
|---|---|
| Controls | `ready`, `mode_clear`, `stop_button`, `gate_opened`, `box_exited` |
| Environment | `intersection_detected`, `intersection_type_detected(type)`, `turn_sign_detected(direction)`, `intersection_exited`, `static_obstacle_detected`, `dynamic_obstacle_detected`, `obstacle_passed`, `barred_area_detected`, `barred_area_passed`, `crosswalk_detected`, `waiting_areas_checked`, `crosswalk_passed`, `parking_zone_detected`, `expressway_detected`, `expressway_ended`, `speed_limit_detected`, `speed_limit_ended`, `start_line_crossed` |
| Teams | `parking_spot_found(side)`, `parked`, `parking_zone_exited`, `route_found`, `no_route_known`, `landmark_passed(id)`, `landmark_mapped(id)`, `turning(direction)` |

`type`: `stop_line`, `give_way_line`, `no_line`. `direction`, `side`: `left`, `right`
(`turning` also `off`). `mission_goal_reached` is sent only by the YAML itself.

Rules:

- Report buttons as edges (one press, one event), debounce `gate_opened` against dropouts.
- Report each element only once (remember `tracked_id`), at most one per tick. Elements on the
  track never overlap.
- Send the events that start an element (`intersection_detected`, `crosswalk_detected`, …) only
  while `LANE_FOLLOW` or `FD_DRIVE` is active, otherwise hold them back.
- Send `turn_sign_detected` and `intersection_type_detected` only while `X_APPROACH` is active,
  the turn sign first.
- Send `start_line_crossed` only while `IN_MISSION` is active. The line is right behind the start
  box; if the event is lost, Smarty drives one lap too many.
- Determine "passed" from the distance driven (`/sensor/velocity`) and start counting when Smarty
  pulls out, because the obstacle leaves the camera image during that manoeuvre.
- Remember the sign type before the intersection, the sign leaves the image earlier.
- Forget everything remembered when `ARMED` is entered, a new attempt starts there.

### `output` (`output/output.py`)

The YAML calls these methods. They only store the request, it is sent at the end of the tick in
`publish()`.

| Method | Values |
|---|---|
| `drive(order)` | driving order, see below |
| `indicator(direction)` | `off`, `left`, `right`, `hazard` |
| `light_code(code, blinking=False)` | mode, `stopped` or `None` |
| `speed_limit(active)` | `True`, `False` |
| `plan_route(target_id)` | landmark ID for the navigation |

### Driving orders (`output/driving_orders.py`)

Speeds are starting values from the old state machine, "open" means: ask us. An active speed limit
applies on top. Add a test that every order in the YAML exists in the table.

| Order | Behaviour | Speed in m/s |
|---|---|---|
| `stand_still`, `brake_immediately` | stand still / brake at once | 0 |
| `straight` | straight out of the start box | 0.2 |
| `both_lanes` | Free Drive, both lanes allowed | 1.0 |
| `right_lane` | keep to the right lane | 0.5 |
| `left_lane` | past the obstacle or barred area | 0.3 |
| `change_lane_left`, `change_lane_right` | change to the other lane | 0.2 |
| `expressway` | right lane, possibly faster | open |
| `cross_straight`, `cross_left`, `cross_right` | cross the intersection | 0.1 |
| `slow_down` | approach slowly | 0.1 |
| `drive_over_crosswalk` | cross without stopping | 0.1 |
| `stop_at_line`, `stop_before_crosswalk`, `wait_before_obstacle`, `wait_before_barred_area` | brake to a standstill based on `sensors.distance` | 0.1 → 0 |
| `follow` | keep 300 mm distance based on `sensors.distance` | at most 0.3 |
| `remote_limited` | remote control steers | at most 0.3 |
| `remote_unlimited` | remote control steers, debug only | no limit |
| `search_parking_spot`, `park`, `leave_parking_spot` | clarify with the parking team | open |
| `record_map`, `follow_route`, `explore_track` | clarify with the navigation team | open |

## Topics

### Input

| Topic | Type | Content |
|---|---|---|
| `/remote/rc_state` | UInt8 | `RemoteState`: 0 autonomous, 1 remote control |
| `/remote/drive_mode` | UInt8 | `DriveMode`: 0 undefined, 1 Free Drive, 2 Obstacle, 3 Navigation |
| `/sensor/velocity` | Float32 | actual speed from the embedded board, presumably m/s |
| `/tracking/state` | state_msgs/State | list of `TrackedObject`: signs and objects |
| `/path_planning/target/left`, `/right` | state_msgs/Float32ArrayStamped | polynomial of the left / right **lane centre** |
| `/crossing_detection/result` | Float32MultiArray | 6 values per line: `CrossingLineType`, x1, y1, x2, y2, confidence |

- **`TrackedObject`:** `tracked_id`, `class_id`, `position_x/y`, `velocity_x/y`, `confidence`,
  `width`. All float64, positions in mm, x forward, y to the left. `class_id` is a value from
  `OBJECTS` or `SIGNS`, skip unknown values.
- **Velocities are relative to Smarty** (tracking does not remove the car's own motion). A static
  obstacle has `velocity_x` ≈ −own speed.
- **Polynomials:** highest power first, pass directly to `np.poly1d`. The comment "low-to-high"
  in the old code is wrong. Calculated in metres.
- **Lines:** points in mm. While crossing detection is inactive it sends empty lists.

### Output

| Topic | Type | Content |
|---|---|---|
| `/control/velocity/target` | Float32 | target speed in m/s |
| `/path_planning/target/pose` | Vector3 | x, y in m, z = angle in degrees; read by the lateral control |
| `/state_machine/goal_lane` | String | `left_lane` or `right_lane` (`Location`) |
| `/state_machine/path_planning/direction` | String | `left`, `right`, `straight` |
| `/lights` | UInt8 | `Light`: 0 normal, 1 right, 2 left, 3 hazard lights |
| `/state_machine/debug/state` | String | active state |

So far the old state machine calculated the target pose from the polynomial of the target lane
(`_ref_point_controller` in `state_machine_node.py`). When driving straight it was `0, 0, 0`.

### Enum values (`smarty_utils.enums`, always import, never copy)

- `OBJECTS`: VEHICLE 2, PEDESTRIAN 10
- `SIGNS`: STOP 1, NO_OVERTAKING 3, NO_OVERTAKING_LIFTED 4, FAST_TRACK 5,
  FAST_TRACK_LIFTED 6, SPEED_LIMIT_30 7, SPEED_LIMIT_30_LIFTED 8, CROSSWALK 9,
  PRIORITY_ONCOMING_TRAFFIC 13 (barred area), PARKING 14, TURN_LEFT 15, TURN_RIGHT 16,
  GIVE_WAY 17, PRIORITY 18, PEDESTRIAN_ISLAND 19
- `CrossingLineType`: EGO_SOLID 0 (stop line), EGO_DOTTED 1 (give-way line), then OPP, RIGHT, LEFT

### Thresholds from the old state machine

Starting values for `config/ros_params.yaml`, to be tuned on the track.

| What | Value |
|---|---|
| Intersection detected | 600 mm |
| Crosswalk, barred area, parking zone, expressway, no-passing zone detected | 800 mm |
| Obstacle ahead | 900 mm |
| Speed limit and turn sign | 500 mm |
| Left lane clear / oncoming traffic | nothing closer than 2500 mm for 3 s |
| Obstacle with priority | 750 mm |
| Watch pedestrians | 1200 mm, 3 s |
| Minimum confidence of lines | 0.5 |
| Lane width | 400 mm |
| Speed limit 30 | 0.83 m/s |
| Start box exited | after 4 s |

## Package and commands

The workspace is `smarty_workspace`, packages live in `src/`. Package template:
`ros2_example_package` or the first commit of the old state machine repository.

```bash
make build PKG=state_machine     # build
make test                        # ruff, pyright and all tests
pre-commit run --all-files
```

- Use the base class `SmartyNode` from `smarty_utils.smarty_node`: topics as parameters,
  `node_parameters`, `subscribed_topics`, `published_topics`. Default QoS is `depth=1`.
  It already provides `debug`, `state`, `active` and `reset()`, do not override these names.
- Add `sismic==1.6.14` to `requirements.txt`.
- `setup.py` installs `config/`. Load `smarty.yaml` via
  `get_package_share_directory("state_machine")`.
- Ruff requires type annotations and Google docstrings.

## Open points (don't guess, ask)

- **Who activates the other nodes?** `SmartyNode` starts with `state` 0 (inactive), and crossing
  detection is set to 0 in its configuration. So far the old state machine activated all of them.
  We decided that this is no longer our job, so someone else has to do it. Likewise: who sends
  `/control/active` to the lateral control?
- **Target pose:** we calculate it for now (`output.py`), path planning takes over later.
- **Buttons:** there are no topics yet for Ready, Mode Clear and Stop.
- **Mapping:** `DriveMode` has no value for it.
- **Light code:** `Light` only knows indicators. The team still has to decide the colour per mode.
- **QR code at the gate, start line, type of the centre line:** nobody provides these yet.
  The old code treated a STOP sign closer than 500 mm as a closed gate.
- **Parking and navigation:** no topics for us yet. `parking` only sends a debug image,
  `navigation` was still the empty package template when we last looked.
- **Turning right:** `pathplanning` sets the same value for `left` and `right`
  (`crossing_state = -1`), probably a bug. It also reads the direction topic only if its
  parameter `crossing_interference` is on (default: off).
- **`debug` for the remote control:** solved, `debug` of the YAML is set by the separate parameter
  `remote_unlimited`. The parameter `debug` of `SmartyNode` is only for logs.
- **`T_HAZARD_LIGHTS`** in the YAML (1 s) is a placeholder.

## Do not copy from the old code

- `intersection/approach.py`: the exit condition at the stop line is inverted.
- `driving.py`: the "lifted" sign also starts the no-passing zone there.
- Estimating distances from time. `/sensor/velocity` is available now.
- YASMIN, threads, blocking loops and the Flask web app.
