# easy-statemachine

Define hierarchical state machines in Python and run them on the Easy-statemachine
C++14 engine. Use CPython 3.10 or later. No ROS installation or background worker
is required.

```sh
python -m pip install easy-statemachine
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

For a source checkout, run `python -m pip install .` in the repository root
with a C++14 compiler and matching CPython development headers. A compatible
wheel already contains the native engine.

Follow the [hands-on Python tutorial in Chinese](https://github.com/dmouD/Easy-statemachine/blob/main/docs/python_tutorial.md)
to run six examples using just the installed package. The
[patrol recovery script](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/resume_patrol.py)
compares all three history modes. The shorter
[patrol example](https://github.com/dmouD/Easy-statemachine/blob/main/easy_sm_python/examples/patrol.py)
also shows how to handle a global emergency stop. The
[Python API guide](https://github.com/dmouD/Easy-statemachine/blob/main/docs/python_api.md)
describes callbacks, queue limits and lifecycle behavior in Chinese.
