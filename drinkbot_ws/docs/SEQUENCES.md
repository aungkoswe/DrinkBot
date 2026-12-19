# DrinkBot Interaction Sequences

## 1. Order lifecycle (MenuOS → Arm → DS → receipt)

```mermaid
sequenceDiagram
    autonumber
    participant P as Platform / UI
    participant M as MenuOS
    participant A as Arm System
    participant MV as move_group (MoveIt 2)
    participant G as Gazebo (gzserver)
    participant D as Dispensing System

    P->>M: CreateOrder(recipe_id, size_scale)
    M->>M: look up recipe, scale quantities
    M-->>P: accepted, order_id
    M->>A: ProcessOrder.goal(order_id, steps[])
    A->>D: VerifyJar(ingredient) [preflight each step]
    D-->>A: present + level ok

    A->>G: SpawnEntity(cup) at pick slot
    A->>MV: open gripper, hover, descend
    MV->>G: arm_controller trajectories
    A->>MV: close gripper (0.0115 m)
    A->>MV: attach planning-scene object (cup)
    A->>MV: lift, move over bay, descend, open
    A->>MV: detach (cup now sits in bay)
    A-->>M: feedback(stage=PLACE_CUP, progress≈0.36)
    A->>G: publish /station/bay_cup = "cup_ORD-XXXXXX"

    A->>MV: goto_named("watch")   % clear of nozzles
    loop for each recipe step i
        A->>D: DispenseAuthorize(order_id, i, ingredient, qty)
        D-->>A: token (single-use)
        A->>D: DispenseIngredient.goal(token, ...)
        loop metered dispensing
            D->>D: pump at flow_g_per_s, scale accumulates
            D-->>A: feedback(dispensed_g, target_g)
            A-->>M: feedback(stage=DISPENSE, progress, dispensed[])
        end
        D-->>A: result(success, dispensed_g)   % completion ack
        D->>D: ledger[(order_id, i)] = measured qty
    end

    A->>G: pick cup from bay, publish /station/bay_cup = ""
    A->>MV: move to serving tray, place cup
    A->>MV: goto_named("home")
    A-->>M: result(success, dispensed[])
    M-->>P: OrderStatus(SUCCEEDED, per-ingredient receipt)
```

## 2. Dispense handshake detail (authorization + coordination)

```mermaid
sequenceDiagram
    autonumber
    participant A as Arm System
    participant D as Dispensing System

    A->>D: authorize(order_id, step_seq, ingredient, qty)
    D->>D: safety stop? latched fault? busy? duplicate in ledger?
    D->>D: jar present? level >= qty - tolerance?
    D-->>A: token (bound to order/step/ingredient/qty, TTL 120 s)
    A->>D: dispense(token, order_id, step_seq, ingredient, qty)
    D->>D: token valid, unused, matches request?
    D->>D: GATED: bay_cup non-empty AND arm stage == DISPENSE
    D->>D: VERIFYING -> DISPENSING
    loop until dispensed >= qty - tolerance
        D->>D: jar.level -= flow*dt; scale += flow*dt (+noise)
        D-->>A: feedback(state, dispensed_g)
    end
    D->>D: ledger.record(order_id, step_seq)  % idempotency
    D-->>A: result(success, dispensed_g)       % completion ack
    Note over D: A replayed dispense for the same<br/>(order_id, step_seq) is refused:<br/>E_DUPLICATE_BLOCKED + original qty
```

## 3. Fault handling & recovery

```mermaid
sequenceDiagram
    autonumber
    participant M as MenuOS
    participant A as Arm System
    participant D as Dispensing System

    A->>D: authorize(syrup, 20 g)
    D-->>A: token
    A->>D: dispense(token, ...)
    D->>D: scale stalls (jam injected)
    D-->>A: result(fail, E_SCALE_NO_PROGRESS)
    Note over D: transient fault: NOT latched
    A->>D: authorize(syrup, 20 g)  % retry #1
    D-->>A: token
    A->>D: dispense(token, ...)
    D->>D: stall persists (stall_window_s exceeded)
    D-->>A: result(fail, E_SCALE_NO_PROGRESS)
    A->>A: retries exhausted -> OrderAborted
    A->>A: cleanup: detach cup from scene, open gripper, re-home
    A-->>M: result(success=false, stage_reached, fault_codes[])
    M-->>M: OrderStatus(FAILED) -- operator notified
    Note over D: latched faults (jar missing/low/empty,<br/>valve stuck, safety stop) instead set state FAULT<br/>and refuse ALL new authorizations until<br/>/ds/reset_faults is called.
```

## 4. Equipment safety stop

```mermaid
sequenceDiagram
    autonumber
    participant S as Safety source (operator / E-stop relay)
    participant A as Arm System
    participant MV as move_group
    participant D as Dispensing System

    S->>A: SetSafetyStop(active=true, reason)
    A->>MV: cancel in-flight MoveGroup + gripper goals
    A-->>S: ok (state = ESTOPPED)
    A->>D: /safety/stop_state = true (latched)
    D->>D: pumps/valves closed, active dispense aborted
    D->>D: latch E_SAFETY_STOP (state = SAFETY_STOP)

    S->>A: SetSafetyStop(active=false)
    A->>A: best-effort goto_named("home")
    A-->>S: ok (state = IDLE)
    A->>D: /safety/stop_state = false
    Note over D: still latched until operator calls /ds/reset_faults
```

## 5. Duplicate-dispense attack/replay attempts

| Attempt | Outcome |
| --- | --- |
| Same `(order_id, step_seq)` dispense goal replayed | refused before motion: `E_DUPLICATE_BLOCKED` |
| Authorize called twice for the same step | second call refused: `E_DUPLICATE_BLOCKED` with original quantities |
| Valid token reused | `E_AUTH_INVALID` (tokens are single-use) |
| Token from another step/ingredient/qty | `E_AUTH_INVALID` (token is bound to the tuple) |
| Token older than `auth_ttl_s` | `E_AUTH_EXPIRED` |
| Dispense without token | `E_AUTH_INVALID` |
| Arm triggers dispense while cup absent | `E_NO_CUP_IN_BAY` |
| Arm not in `DISPENSE` stage | `E_ARM_NOT_CLEAR` |
