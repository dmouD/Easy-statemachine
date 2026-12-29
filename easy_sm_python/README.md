# easy-statemachine

[Documentation](https://dmoud.github.io/Easy-statemachine/) · [Python tutorial](https://dmoud.github.io/Easy-statemachine/python_tutorial/) · [How-to guides](https://dmoud.github.io/Easy-statemachine/how_to/) · [Python API](https://dmoud.github.io/Easy-statemachine/python_api/)

Define hierarchical state machines in Python and run them on the Easy-statemachine
C++14 engine. Use CPython 3.10 or later. The default driver runs in your application thread.
Background actions start workers on demand. ROS is optional.

```sh
python -m pip install --upgrade easy-statemachine
```

Mix a transition dictionary, individual rules and lifecycle decorators.

```python
from easy_sm import Machine

sm = Machine("idle", {"idle": {"go": "moving"}})
sm.on("moving", "stop", "idle")


@sm.enter("moving")
def move(ctx):
    """读取本次移动事件的目标"""
    print(ctx.params["target"])


sm.send("go", target="A")
assert sm.state == "moving"
```

Use `sm.post("stop")` to enqueue an event and `sm.tick()` to run an update.
A function decorated with `@sm.update("moving")` may return an event name.
The first drive starts the machine. Register all rules and callbacks before
that point. State names such as `patrol/moving` identify nested states.

## New in 0.2.0

The [mission example](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/mission.py)
combines time-aware task selection, a background action with one retry and a confidence check.

- Register ordered conditions with `sm.on("scan", "seen", "done", guard=confident)`.
  Add one unconditional fallback last.
- Use `@sm.action("scan", timeout=3, retries=1)` for a worker function or coroutine.
  Call `sm.tick()` periodically to check deadlines and collect results. Use `sm.stop()` in
  a `finally` block. Blocking SDK calls need their own timeout and cooperative cancellation.
- Use `sm.status()` for a snapshot or `@sm.observe` for live transitions.
  Set `trace_capacity` at construction to retain a bounded history. Save it with
  `sm.save_trace("run.jsonl")` and iterate over `replay_trace("run.jsonl")` offline.

## Examples and sources

For a source checkout, run `python -m pip install .` in the repository root
with a C++14 compiler and matching CPython development headers. A compatible
wheel already contains the native engine.

Follow the [hands-on Python tutorial in Chinese](https://github.com/dmouD/Easy-statemachine/blob/main/docs/python_tutorial.md)
to run seven examples using just the installed package. The
[patrol recovery script](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/resume_patrol.py)
compares all three history modes. The shorter
[patrol example](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/patrol.py)
also shows how to handle a global emergency stop. The
[Python API guide](https://github.com/dmouD/Easy-statemachine/blob/main/docs/python_api.md)
describes callbacks, queue limits and lifecycle behavior in Chinese.
