"""Skill layer: the vocabulary between the application and the kinematics.

It is the middle of the layer diagram in PROJECT.md §4:

    Application logic (scenario recipes)
             ↓
    >>> Skill layer (go, scan, touch) <<<
             ↓
    Kinematics and planning
             ↓
    ───── hardware independence boundary ─────

Application code never sees the driver beyond this layer. The loop of "go to a
pose, wait, poll the state, decide what to do on error" is closed in here; a
scenario only says "scan, then touch every target".

Each skill carries its own error handling (§4). None of them raises; they
return a result object. The reason: one failed hole must not bring down the
whole cycle. In industry the normal thing is to skip the hole, count it and
carry on.
"""
