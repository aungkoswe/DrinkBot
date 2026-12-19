#!/usr/bin/env python3
"""Shared string constants for the Dispensing System (DS).

Keeping them in one module avoids drift between the controller, the
protocol module and the docs.
"""


class DSState:
    IDLE = "IDLE"
    AUTHORIZED = "AUTHORIZED"
    VERIFYING = "VERIFYING"
    GATED = "GATED"
    DISPENSING = "DISPENSING"
    COMPLETE = "COMPLETE"
    FAULT = "FAULT"
    SAFETY_STOP = "SAFETY_STOP"

    ALL = (IDLE, AUTHORIZED, VERIFYING, GATED, DISPENSING, COMPLETE, FAULT, SAFETY_STOP)


class DsFault:
    """Fault codes reported by the DS (see docs/DS_PROTOCOL.md)."""

    # jar lifecycle
    E_JAR_MISSING = "E_JAR_MISSING"          # jar not seated in its slot
    E_JAR_LOW = "E_JAR_LOW"                  # not enough content for the request
    E_JAR_EMPTY = "E_JAR_EMPTY"              # jar ran dry mid-dispense
    E_UNKNOWN_INGREDIENT = "E_UNKNOWN_INGREDIENT"
    # authorization
    E_AUTH_INVALID = "E_AUTH_INVALID"        # missing / mismatched / reused token
    E_AUTH_EXPIRED = "E_AUTH_EXPIRED"        # token older than auth_ttl_s
    # coordination
    E_DUPLICATE_BLOCKED = "E_DUPLICATE_BLOCKED"  # ledger already has this step
    E_NO_CUP_IN_BAY = "E_NO_CUP_IN_BAY"
    E_ARM_NOT_CLEAR = "E_ARM_NOT_CLEAR"
    E_BUSY = "E_BUSY"                        # another dispense in progress
    E_INVALID_QTY = "E_INVALID_QTY"
    # hardware
    E_PUMP_TIMEOUT = "E_PUMP_TIMEOUT"        # scale not reaching target in time
    E_SCALE_NO_PROGRESS = "E_SCALE_NO_PROGRESS"
    E_VALVE_STUCK = "E_VALVE_STUCK"
    E_SAFETY_STOP = "E_SAFETY_STOP"
    E_INTERNAL = "E_INTERNAL"                # unexpected DS-side error (guarded services)


# Faults that latch the DS until /ds/reset_faults is called.
LATCHED_FAULTS = {
    DsFault.E_JAR_MISSING,
    DsFault.E_JAR_LOW,
    DsFault.E_JAR_EMPTY,
    DsFault.E_UNKNOWN_INGREDIENT,
    DsFault.E_VALVE_STUCK,
    DsFault.E_SAFETY_STOP,
}

# Faults that are auto-clearable: a fresh authorization + retry is enough.
TRANSIENT_FAULTS = {
    DsFault.E_PUMP_TIMEOUT,
    DsFault.E_SCALE_NO_PROGRESS,
    DsFault.E_AUTH_INVALID,
    DsFault.E_AUTH_EXPIRED,
    DsFault.E_DUPLICATE_BLOCKED,
    DsFault.E_NO_CUP_IN_BAY,
    DsFault.E_ARM_NOT_CLEAR,
    DsFault.E_BUSY,
    DsFault.E_INVALID_QTY,
}


class ArmState:
    """Values published by the arm system on /arm_status (ArmStatus.state)."""

    IDLE = "IDLE"
    EXECUTING = "EXECUTING"
    ESTOPPED = "ESTOPPED"
    FAULT = "FAULT"
