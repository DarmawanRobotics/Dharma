cmake_minimum_required(VERSION 3.8)
project(dharma_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # status
  "msg/ControlStatus.msg"
  "msg/DockingStatus.msg"
  "msg/HealthStatus.msg"
  "msg/LocalizationStatus.msg"
  "msg/MappingStatus.msg"
  "msg/NavigationStatus.msg"
  "msg/OdometryStatus.msg"
  "msg/PlannerStatus.msg"
  "msg/SiteStatus.msg"
  "msg/TripStatus.msg"
  # perception and navigation data
  "msg/AvoidanceCommand.msg"
  "msg/SectorScan.msg"
  "msg/StopPointEvent.msg"
  "msg/Waypoint.msg"
  "msg/WaypointPath.msg"
  # site
  "msg/SiteTag.msg"
  "msg/SiteTags.msg"
  # services
  "srv/GoTo.srv"
  "srv/ListSites.srv"
  "srv/LoadFile.srv"
  "srv/LoadPath.srv"
  "srv/LoadSite.srv"
  "srv/MarkStopPoint.srv"
  "srv/PlanPath.srv"
  "srv/RecordTag.srv"
  "srv/SetChargingPoint.srv"
  "srv/SetDockPose.srv"
  "srv/SetMode.srv"
  "srv/SetPath.srv"
  "srv/SetTag.srv"
  "srv/StartMapping.srv"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
