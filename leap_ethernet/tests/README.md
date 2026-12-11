# Tests

Run the offline unit suite from the fetch-remote workspace root:

```bash
python3 -m unittest discover -s src/leap_inhand/leap_ethernet/tests -p 'test_*.py'
```

These tests mock ROS and do not command hardware. They require NumPy.

## Manual integration and hardware checks

`manual/` contains executable checks, not automatically collected unit tests.
Run the following from `src/leap_inhand/leap_ethernet/`:

| Command | Requirements and behavior |
| --- | --- |
| `python3 tests/manual/action_server_mock.py` | ROS and the LEAP trajectory action server; publishes simulated feedback and sends trajectory goals. Run without a real hand driver on those topics. |
| `uv run python tests/manual/motor_smoke.py --motor 15` | Real UDP-connected hand; configures and moves the selected motor, then disables torque. Omitting `--motor` moves all motors. |
| `uv run python tests/manual/motors_udp.py` | Real UDP-connected hand; configures motors and benchmarks random movements. Produces logs and plots. |

The mock action check requires a sourced ROS Python environment. The UDP
benchmark also requires Matplotlib. All three resolve the local `src/client.py`
when run directly, without requiring an editable install. They are not installed
as production ROS executables.
