# Dispensing System (DS) Wire Protocol

The simulation carries the MenuOS/Arm ↔ DS contract over ROS 2
(`drinkbot_msgs`). When the DS moves to real hardware the **same
semantics** travel over a transport link (serial / CAN / MQTT / HTTP) as
flat JSON frames. `drinkbot_ds/drinkbot_ds/ds_protocol.py` is the single
source of truth for those payloads — the ROS bridge and the firmware
must agree with it byte for byte.

## 1. Frame envelope

Every frame is a JSON object:

```json
{"v": 1, "type": "<TYPE>", "seq": 12, "ts": 1736000000.125, ...}
```

| Field | Type | Notes |
| --- | --- | --- |
| `v` | int | protocol version, currently `1` |
| `type` | string | frame type, see below |
| `seq` | int | monotonic per-link counter; response frames carry the request's `seq` |
| `ts` | float | sender epoch seconds |

## 2. Frame types and payloads

### `AUTHORIZE_REQ` → `AUTHORIZE_RES`
maps to ROS service `/ds/authorize` (`DispenseAuthorize`).

```json
// request
{"v":1,"type":"AUTHORIZE_REQ","seq":1,"ts":0.0,
 "order_id":"ORD-000001","step_seq":0,
 "ingredient_id":"water","quantity_g":150.0}

// response (ok)
{"v":1,"type":"AUTHORIZE_RES","seq":1,"ts":0.0,
 "ok":true,"token":"1f2a...16hexchars","fault_code":"","message":"authorized"}

// response (refused)
{"v":1,"type":"AUTHORIZE_RES","seq":1,"ts":0.0,
 "ok":false,"token":"","fault_code":"E_JAR_LOW",
 "message":"water: need 150.0 g, only 90.2 g left"}
```

Refusal conditions: safety stop engaged, latched fault, another dispense
in progress (`E_BUSY`), duplicate step in ledger, non-positive quantity,
unknown ingredient, jar missing, level below `quantity_g - tolerance`.

### `DISPENSE_CMD` → `DISPENSE_RES` (+ progress frames)
maps to ROS action `/ds/dispense` (`DispenseIngredient`).

```json
// command (token MUST be the unused token from AUTHORIZE_RES)
{"v":1,"type":"DISPENSE_CMD","seq":2,"ts":0.0,
 "token":"1f2a...","order_id":"ORD-000001","step_seq":0,
 "ingredient_id":"water","quantity_g":150.0}

// progress (repeated while metering)  == action feedback
{"v":1,"type":"DISPENSE_RES","seq":2,"ts":0.0,"done":false,
 "state":"DISPENSING","dispensed_g":63.4,"target_g":150.0,
 "flow_g_per_s":12.0}

// final result                       == action result / completion ack
{"v":1,"type":"DISPENSE_RES","seq":2,"ts":0.0,"done":true,
 "success":true,"dispensed_g":150.0,"fault_code":"","message":"..."}
```

On success the DS records `(order_id, step_seq)` in its completion
ledger **before** sending the ack; any replay is refused with
`E_DUPLICATE_BLOCKED` and echoes the originally measured quantity.

### `VERIFY_REQ` → `VERIFY_RES`
maps to `/ds/verify_jar` (`VerifyJar`). At least one of `jar_id` /
`ingredient_id` must be present (ingredient wins).

```json
{"v":1,"type":"VERIFY_REQ","seq":3,"ts":0.0,"ingredient_id":"syrup"}

{"v":1,"type":"VERIFY_RES","seq":3,"ts":0.0,
 "ok":true,"present":true,"level_g":718.4,"capacity_g":800.0,
 "fault_code":"","message":"jar ok"}
```

### `RESET_CMD` → `RESET_RES`
maps to `/ds/reset_faults` (`ResetFaults`). Clears latched faults and
per-jar fault lists.

### `STATUS` (DS → host, unsolicited, ~2 Hz)
maps to topic `/ds/status` (`DsStatus`).

```json
{"v":1,"type":"STATUS","seq":40,"ts":0.0,
 "state":"IDLE","safety_stop":false,
 "active_order_id":"","active_step":0,"fault_code":"","message":"healthy",
 "jars":[
   {"jar_id":"jar_1","ingredient_id":"water","present":true,
    "level_g":1811.2,"capacity_g":2000.0,"flow_g_per_s":12.0,"faults":[]},
   {"jar_id":"jar_6","ingredient_id":"topping","present":false,
    "level_g":0.0,"capacity_g":600.0,"flow_g_per_s":4.0,
    "faults":["E_JAR_MISSING"]}
 ]}
```

### `FAULT_REPORT` (DS → host, unsolicited)
maps to `fault_code`/`message` in `DsStatus` and action results.

```json
{"v":1,"type":"FAULT_REPORT","seq":41,"ts":0.0,
 "order_id":"ORD-000001","step_seq":2,
 "fault_code":"E_JAR_EMPTY","message":"jar_5 ran dry mid-dispense (12.3/20.0 g)"}
```

### `SAFETY_STOP` (host → DS)
maps to the latched `/safety/stop_state` topic: `{"active": true}`.

## 3. DS state machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> VERIFYING : dispense(token) accepted
    VERIFYING --> GATED : jar ok
    VERIFYING --> FAULT : jar missing / level low
    GATED --> DISPENSING : cup in bay AND arm in DISPENSE stage
    GATED --> FAULT : E_NO_CUP_IN_BAY / E_ARM_NOT_CLEAR
    DISPENSING --> COMPLETE : scale >= target - tolerance
    DISPENSING --> FAULT : jar empty / pump timeout / scale stall / valve stuck
    DISPENSING --> SAFETY_STOP : safety stop engaged
    COMPLETE --> IDLE : (ack sent)
    FAULT --> IDLE : /ds/reset_faults (latched faults)
    SAFETY_STOP --> IDLE : stop released + /ds/reset_faults
```

Token lifecycle: `IDLE --authorize--> AUTHORIZED (token stored, TTL 120 s)
--dispense(token)--> VERIFYING` — a token is consumed exactly once, in
`AUTHORIZE_RES.ok` terms; reuse/expiry yields `E_AUTH_INVALID` /
`E_AUTH_EXPIRED`.

## 4. Fault codes

| Code | Class | Meaning | Recovery |
| --- | --- | --- | --- |
| `E_JAR_MISSING` | latched | jar not seated in slot | reseat + reset |
| `E_JAR_LOW` | latched | level below requested qty - tol | refill + reset |
| `E_JAR_EMPTY` | latched | ran dry mid-dispense | refill + reset |
| `E_UNKNOWN_INGREDIENT` | latched | no jar configured for id | config + reset |
| `E_VALVE_STUCK` | latched | valve feedback mismatch | maintenance + reset |
| `E_SAFETY_STOP` | latched | safety stop engaged | release stop + reset |
| `E_AUTH_INVALID` | transient | token missing/reused/mismatched | re-authorize |
| `E_AUTH_EXPIRED` | transient | token older than `auth_ttl_s` | re-authorize |
| `E_DUPLICATE_BLOCKED` | by design | step already in ledger | none — correct behaviour |
| `E_NO_CUP_IN_BAY` | transient | bay cup sensor empty | arm re-places cup |
| `E_ARM_NOT_CLEAR` | transient | arm not in DISPENSE stage | arm parks, retry |
| `E_BUSY` | transient | another dispense active | wait, re-authorize |
| `E_INVALID_QTY` | transient | quantity <= 0 | fix order |
| `E_PUMP_TIMEOUT` | transient | target not reached in `1.8 × qty/flow` | 1 retry, then order fails |
| `E_SCALE_NO_PROGRESS` | transient | scale stalled `stall_window_s` | 1 retry, then order fails |

## 5. Firmware notes (real hardware)

* **Framing**: newline-delimited JSON over USB-serial (115200 8N1) or
  MQTT topics `ds/cmd` / `ds/evt`; keep frames < 1 KB.
* **Timing**: `DISPENSE_CMD` must be answered with a first progress
  frame within 500 ms; final `DISPENSE_RES` within
  `1.8 × quantity_g / flow_g_per_s + 2 s`.
* **Idempotency**: the ledger MUST be persisted (NVS/EEPROM/DB) keyed on
  `(order_id, step_seq)`; on boot the DS re-publishes its ledger bounds
  in `STATUS`.
* **Safety**: `SAFETY_STOP` must be handled in firmware ISR context
  (hardware line preferred) — pumps/valves off within one control cycle,
  independent of the JSON layer.
* **Units**: grams, grams/second — the tolerance in ROS side is
  `quantity_tolerance_g = 1.0`.
* **Validation**: use `ds_protocol.validate()` in the bridge; the module
  self-tests with `python3 ds_protocol.py`.
