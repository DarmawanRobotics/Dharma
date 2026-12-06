# One fiducial tag declared in the active site's tags file (an element of SiteTags).

# the tag marks the dock
string ROLE_DOCK = "dock"

string frame              # TF frame of the tag, the key in the tags file
int32 id -1               # marker id within the family (-1: not declared)
string family             # neutral family name, e.g. tag36h11, aruco_4x4_50 (empty: not declared)
float32 size              # m, edge of the black square (0: not declared)
string role               # empty: none, or ROLE_DOCK
