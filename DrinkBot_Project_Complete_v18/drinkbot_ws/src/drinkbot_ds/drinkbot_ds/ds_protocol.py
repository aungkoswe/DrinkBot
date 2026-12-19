#!/usr/bin/env python3
"""Dispensing System JSON payload protocol.

In this simulation the MenuOS/Arm<->DS contract is carried by the ROS 2
interfaces of ``drinkbot_msgs`` (action ``DispenseIngredient`` and the
``/ds/*`` services). When the DS moves from simulation to real firmware the
same semantics will travel over a transport link (serial / CAN / MQTT / HTTP)
as flat JSON frames. This module is the single source of truth for those
payloads so the ROS bridge and the firmware stay byte-compatible.

Every frame is::

    {"v": 1, "type": "<TYPE>", "seq": <int>, "ts": <float epoch s>, ...}

See docs/DS_PROTOCOL.md for the full field-by-field specification.
"""

import json
import time
from typing import Any, Dict, Optional, Tuple

PROTOCOL_VERSION = 1

# Frame types (request -> response pairing)
T_AUTHORIZE_REQ = "AUTHORIZE_REQ"
T_AUTHORIZE_RES = "AUTHORIZE_RES"
T_DISPENSE_CMD = "DISPENSE_CMD"
T_DISPENSE_RES = "DISPENSE_RES"
T_VERIFY_REQ = "VERIFY_REQ"
T_VERIFY_RES = "VERIFY_RES"
T_RESET_CMD = "RESET_CMD"
T_RESET_RES = "RESET_RES"
T_STATUS = "STATUS"
T_FAULT = "FAULT_REPORT"
T_STOP = "SAFETY_STOP"

_REQUIRED_ENVELOPE = ("v", "type", "seq", "ts")


def _envelope(frame_type: str, seq: int, ts: Optional[float] = None) -> Dict[str, Any]:
    return {
        "v": PROTOCOL_VERSION,
        "type": frame_type,
        "seq": int(seq),
        "ts": float(time.time() if ts is None else ts),
    }


def validate(payload: Dict[str, Any]) -> Tuple[bool, str]:
    """Structural validation of an incoming frame.

    Returns (ok, error) where error is "" when ok. Field *semantics*
    (authorization state machine, ledger, ...) stay on the DS side; this
    only guards the wire format.
    """
    if not isinstance(payload, dict):
        return False, "payload is not an object"
    for key in _REQUIRED_ENVELOPE:
        if key not in payload:
            return False, f"missing envelope field '{key}'"
    if payload["v"] != PROTOCOL_VERSION:
        return False, f"unsupported protocol version {payload['v']!r}"

    ftype = payload.get("type")
    if ftype == T_AUTHORIZE_REQ:
        for f in ("order_id", "step_seq", "ingredient_id", "quantity_g"):
            if f not in payload:
                return False, f"AUTHORIZE_REQ missing '{f}'"
    elif ftype == T_DISPENSE_CMD:
        for f in ("token", "order_id", "step_seq", "ingredient_id", "quantity_g"):
            if f not in payload:
                return False, f"DISPENSE_CMD missing '{f}'"
    elif ftype == T_VERIFY_REQ:
        if "jar_id" not in payload and "ingredient_id" not in payload:
            return False, "VERIFY_REQ needs 'jar_id' or 'ingredient_id'"
    elif ftype == T_RESET_CMD:
        pass
    elif ftype in (T_AUTHORIZE_RES, T_DISPENSE_RES, T_VERIFY_RES, T_STATUS, T_FAULT, T_STOP, T_RESET_RES):
        pass  # responses are produced by the DS, not consumed
    else:
        return False, f"unknown frame type {ftype!r}"
    return True, ""


# --------------------------------------------------------------------------
# Builders (used by a future transport bridge; also handy for fixtures)
# --------------------------------------------------------------------------

def authorize_req(seq: int, order_id: str, step_seq: int, ingredient_id: str,
                  quantity_g: float) -> Dict[str, Any]:
    return {
        **_envelope(T_AUTHORIZE_REQ, seq),
        "order_id": order_id,
        "step_seq": int(step_seq),
        "ingredient_id": ingredient_id,
        "quantity_g": float(quantity_g),
    }


def dispense_cmd(seq: int, token: str, order_id: str, step_seq: int,
                 ingredient_id: str, quantity_g: float) -> Dict[str, Any]:
    return {
        **_envelope(T_DISPENSE_CMD, seq),
        "token": token,
        "order_id": order_id,
        "step_seq": int(step_seq),
        "ingredient_id": ingredient_id,
        "quantity_g": float(quantity_g),
    }


def verify_req(seq: int, jar_id: str = "", ingredient_id: str = "") -> Dict[str, Any]:
    return {
        **_envelope(T_VERIFY_REQ, seq),
        "jar_id": jar_id,
        "ingredient_id": ingredient_id,
    }


def reset_cmd(seq: int) -> Dict[str, Any]:
    return _envelope(T_RESET_CMD, seq)


def status_frame(seq: int, state: str, jars, safety_stop: bool,
                 active_order_id: str, active_step: int,
                 fault_code: str, message: str) -> Dict[str, Any]:
    """jars: iterable of dicts with the JarStatus fields."""
    return {
        **_envelope(T_STATUS, seq),
        "state": state,
        "jars": list(jars),
        "safety_stop": bool(safety_stop),
        "active_order_id": active_order_id,
        "active_step": int(active_step),
        "fault_code": fault_code,
        "message": message,
    }


def fault_report(seq: int, order_id: str, step_seq: int, fault_code: str,
                 message: str) -> Dict[str, Any]:
    return {
        **_envelope(T_FAULT, seq),
        "order_id": order_id,
        "step_seq": int(step_seq),
        "fault_code": fault_code,
        "message": message,
    }


# --------------------------------------------------------------------------
# Self test: python3 ds_protocol.py
# --------------------------------------------------------------------------

def _self_test() -> int:
    frames = [
        authorize_req(1, "ORD-000001", 0, "water", 150.0),
        dispense_cmd(2, "abc123", "ORD-000001", 0, "water", 150.0),
        verify_req(3, ingredient_id="water"),
        reset_cmd(4),
        status_frame(5, "IDLE", [{
            "jar_id": "jar_1", "ingredient_id": "water", "present": True,
            "level_g": 1800.0, "capacity_g": 2000.0, "flow_g_per_s": 12.0,
            "faults": [],
        }], False, "", 0, "", ""),
        fault_report(6, "ORD-000001", 0, "E_JAR_MISSING", "jar not seated"),
    ]
    ok = True
    for f in frames:
        raw = json.dumps(f)
        good, err = validate(json.loads(raw))
        if not good:
            print(f"FAIL {f['type']}: {err}")
            ok = False
    bad, err = validate({"v": 1, "type": "NOPE", "seq": 1, "ts": 0.0})
    if bad:
        print("FAIL unknown type accepted")
        ok = False
    print("ds_protocol self test:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(_self_test())
