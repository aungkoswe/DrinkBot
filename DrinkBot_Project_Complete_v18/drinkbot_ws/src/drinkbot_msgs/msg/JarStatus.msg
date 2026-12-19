# Live status of one ingredient jar inside the Dispensing System (DS).
string jar_id             # e.g. jar_1
string ingredient_id      # e.g. water
bool present              # jar physically seated in its slot (sensor)
float64 level_g           # remaining content per virtual scale [grams]
float64 capacity_g        # jar capacity [grams]
float64 flow_g_per_s      # calibrated pump/valve flow rate [grams/second]
string[] faults           # active jar-scoped fault codes (may be empty)
