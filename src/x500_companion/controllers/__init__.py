"""Autonomy controllers. Each one is a strict state machine that returns
setpoints and actions. None of them touches the MAVLink link directly: the
orchestrator passes every output through the safety envelope first.
"""
