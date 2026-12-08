# docking_node -> docking/status (latched): docking onto a charger marked by a fiducial tag
# (tag mode), or at the active site's charging point with the robot's own charging program
# (charging_point mode).

uint8 IDLE = 0
uint8 SEARCHING = 1       # waiting for the dock tag to come into view
uint8 CENTERING = 2       # turning / sliding until the tag is centred on the approach line
uint8 APPROACHING = 3     # moving toward the dock, kept centred, until the goal distance
uint8 SETTLING = 4        # holding still, then checking the final pose against the tag
uint8 BACKING_OFF = 5     # moving away from the dock before another attempt
uint8 ENGAGING = 6        # the engage hooks run (the robot couples with the dock)
uint8 CHARGING = 7        # the start-charge hooks run, then, only when a charge confirmation
                          # is configured, waiting for the battery to report charging
uint8 DOCKED = 8          # on the dock (charging_point: the robot's program docked it, or,
                          # without start-charge hooks, aligned at the charging point)
uint8 UNDOCKING = 9       # stop-charge and release hooks, then backing away from the dock
                          # (charging_point: stop-charge hooks, then waiting for the robot's
                          # program to leave the dock)
uint8 FAILED = 10
uint8 GOING = 11          # charging point: navigation drives to it (planner or straight legs)
uint8 ALIGNING = 12       # charging point: settling, then turning in place to its heading
uint8 PROGRAM = 13        # charging point: the robot's own charging program runs; Dharma sends
                          # nothing

std_msgs/Header header    # frame: odom in tag mode, map in charging_point mode
uint8 state
string mode               # tag | charging_point (the last docking; '' none yet)
string[] pause_reasons    # disarmed (the control mux has not armed docking yet); charging point,
                          # GOING: the follower's pause reasons
bool tag_visible          # a fresh detection of the dock tag
float32 tag_age           # s since the last detection (inf: never)
float32 remaining         # m still to move toward the dock (goal frame); charging point: the
                          # straight-line distance to it
float32 lateral           # m, robot beside the approach line (+left of the line); charging
                          # point: beside the line along its heading (+left)
float32 yaw_error         # rad, robot heading minus the goal heading (charging point: its yaw)
uint32 attempt            # 1 for the first approach, +1 for every retry (tag mode)
bool charging             # the robot charges: charge_state charging, else the battery's status
                          # (charging or full); the battery alone in tag mode or without a
                          # charge_state
string charge_state       # the driver's charge_state (Driver Contract): idle, docking, charging,
                          # undocking, error; '' unknown
string message
