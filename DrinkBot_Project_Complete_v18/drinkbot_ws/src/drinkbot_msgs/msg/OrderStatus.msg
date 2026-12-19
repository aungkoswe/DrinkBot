# MenuOS-facing order lifecycle status, published on /menuos/order_status.
#
# status is one of: QUEUED | IN_PROGRESS | SUCCEEDED | FAILED
string order_id
string recipe_id
string status
string stage              # arm-side stage while IN_PROGRESS, else ""
float64 progress          # 0.0 .. 1.0
string message
