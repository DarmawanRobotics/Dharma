# docking_node -> docking/status (latched): docking onto a charger marked by a fiducial tag.

uint8 IDLE = 0
uint8 SEARCHING = 1       # waiting for the dock tag to come into view
uint8 CENTERING = 2       # turning / sliding until the tag is centred on the approach line
uint8 APPROACHING = 3     # moving toward the dock, kept centred, until the goal distance
uint8 SETTLING = 4        # holding still, then checking the final pose against the tag
uint8 BACKING_OFF = 5     # moving away from the dock before another attempt
uint8 ENGAGING = 6        # the engage hooks run (the robot couples with the dock)
uint8 CHARGING = 7        # the start-charge hooks run, then, only when a charge confirmation
                          # is configured, waiting for the battery to report charging
uint8 DOCKED = 8          # on the dock
uint8 UNDOCKING = 9       # stop-charge and release hooks, then backing away from the dock
uint8 FAILED = 10

std_msgs/Header header
uint8 state
string[] pause_reasons    # disarmed (the control mux has not armed navigation yet)
bool tag_visible          # a fresh detection of the dock tag
float32 tag_age           # s since the last detection (inf: never)
float32 remaining         # m still to move toward the dock (goal frame)
float32 lateral           # m, robot beside the approach line (+left of the line)
float32 yaw_error         # rad, robot heading minus the goal heading
uint32 attempt            # 1 for the first approach, +1 for every retry
bool charging             # the battery reports charging (or full)
string message
