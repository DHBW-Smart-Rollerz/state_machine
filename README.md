# State Machine Package

[![Build](https://github.com/DHBW-Smart-Rollerz/state_machine/actions/workflows/build.yaml/badge.svg)](https://github.com/DHBW-Smart-Rollerz/state_machine/actions/workflows/build.yaml)
[![Test](https://github.com/DHBW-Smart-Rollerz/state_machine/actions/workflows/test.yaml/badge.svg)](https://github.com/DHBW-Smart-Rollerz/state_machine/actions/workflows/test.yaml)

This repository contains the state machine of the model car Smarty as a ROS 2 node (Python). It
decides what the car does: which lane, which speed, when to stop, overtake, turn or indicate.

The driving logic is a statechart in [config/smarty.yaml](config/smarty.yaml), which is executed by
[Sismic](https://sismic.readthedocs.io). The Python code translates the ROS messages into events and
conditions for the statechart, and its decisions into messages for the car.

> **Status:** Free Drive and Obstacle Evasion work in the tests, but were not driven on the car yet.
> Parking, mapping and navigation are placeholders. The buttons for Ready, Mode Clear and Stop have
> no publisher yet. All open points are listed in [CLAUDE.md](CLAUDE.md#open-points-dont-guess-ask).

## How it works

The node runs 50 times per second:

1. **Store:** the subscribers save the latest messages.
2. **Translate:** something that happens becomes an event ("crosswalk detected"), something that
   lasts becomes a field of `sensors` ("left lane is clear").
3. **Decide:** Sismic runs the statechart.
4. **Act:** the driving order of the active state becomes lane, speed and direction.

## Usage

All commands are run in the root of the workspace.

```bash
make build PKG=state_machine
source install/setup.bash # or setup.zsh
ros2 launch state_machine state_machine.launch.py
```

| Launch argument | Default | Meaning |
|---|---|---|
| `params_file` | `config/ros_params.yaml` | File with all parameters |
| `debug` | `False` | Debug mode of the node |

See what the state machine is doing:

```bash
ros2 topic echo /state_machine/debug/state
```

If the node does not start because Sismic is missing, run `make install_python`.

## Configuration

- [config/ros_params.yaml](config/ros_params.yaml): topics, distances, times and speeds. The meaning
  of every value is explained in the source file named in the comment above it.
- [config/smarty.yaml](config/smarty.yaml): the statechart. Names of events, fields and driving
  orders have to match the code, the tests check this.

## Structure

- `config/`: Statechart and parameters
- `launch/`: Launch file
- `state_machine/`: Source code
  - `state_machine_node.py`: The node, connects everything
  - `input/`: Subscribers, and the translation into events and fields (steps 1 and 2)
  - `logic/`: Sismic interpreter and the fields of `sensors` (step 3)
  - `output/`: Driving orders and publishers (step 4)
- `test/`: Tests. `test_driving.py` drives along a small simulated track

## Tests

```bash
make test                                 # all packages
cd src/state_machine && python -m pytest test # only this one
```

## Contributing

1. Create a branch from `jazzy`, never commit to `jazzy` directly.
2. Read [CLAUDE.md](CLAUDE.md), it explains the architecture, all topics and the open points.
3. Make your changes and add tests for them.
4. Run `pre-commit run --all-files` and the tests.
5. Open a pull request against `jazzy` with a clear description.

## License

This repository is licensed under the MIT license. See [LICENSE](LICENSE) for details.
