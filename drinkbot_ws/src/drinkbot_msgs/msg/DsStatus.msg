# Aggregated status of the Dispensing System, published on /ds/status.
#
# state is one of:
#   IDLE | AUTHORIZED | VERIFYING | GATED | DISPENSING | COMPLETE | FAULT | SAFETY_STOP
string state
JarStatus[] jars
bool safety_stop          # true while the equipment safety stop is engaged
string active_order_id    # order currently being dispensed ("" when idle)
uint32 active_step        # step sequence number within the order
string fault_code         # current latched fault code ("" when healthy)
string message            # human readable detail for the current state
