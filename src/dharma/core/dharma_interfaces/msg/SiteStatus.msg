# site_manager_node -> site/status (latched): the active site and what it holds.

std_msgs/Header header
string site               # empty: none loaded
string[] sites            # every site on the robot
bool has_map
bool mapping              # a mapping session is running
uint32 tags               # recorded fiducials
uint32 routes             # taught routes
bool has_charging_point   # the site's charging_point.json (site/set_charging_point)
float64 charging_x        # m, map frame
float64 charging_y        # m
float64 charging_yaw      # rad
bool has_dock_pose        # the site's dock_pose.json: the robot's map pose resting on its dock
float64 dock_x            # m, map frame
float64 dock_y            # m
float64 dock_yaw          # rad
string message
