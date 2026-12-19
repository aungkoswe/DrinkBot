# Live status of the Robotic Arm System, published on /arm_status.
#
# state is one of: IDLE | EXECUTING | ESTOPPED | FAULT
# stage (while EXECUTING) is one of:
#   CUP_SPAWN | PICK_CUP | MOVE_TO_BAY | PLACE_CUP | DISPENSE |
#   PICK_FROM_BAY | MOVE_TO_SERVE | PLACE_SERVE | RETURN_HOME
string state
string order_id
string stage
string message
bool safety_stop
bool cup_in_bay           # a cup is sitting in the DS dispensing bay
string cup_model          # Gazebo model name of the cup being handled ("" if none)
