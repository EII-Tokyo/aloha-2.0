# FreeCAD Live Bridge

This folder lets Codex drive FreeCAD through a small macro that watches a local
Python command file.

## How to run

1. Open FreeCAD.
2. Open the macro file:
   `/home/eii/aloha-2.0/freecad_bridge/live_bridge.FCMacro`
3. Run the macro once.
4. Keep FreeCAD open.

The macro watches:

`/home/eii/aloha-2.0/freecad_bridge/command.py`

When `command.py` changes, FreeCAD executes it automatically. Errors are printed
in the FreeCAD report view with the `[CodexBridge]` prefix.

## Typical workflow

Tell Codex what to change in the model. Codex edits `command.py`, and the macro
reruns it in FreeCAD within about one second.

The included `command.py` creates a simple demo part so you can confirm the
bridge is working.

## Stop the bridge

Close FreeCAD, or run this in FreeCAD's Python console:

```python
import FreeCAD as App
state = getattr(App, "_codex_live_bridge_state", None)
if state and state.get("timer"):
    state["timer"].stop()
```
