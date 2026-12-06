# site_manager_node -> site/tags (latched): the tags declared by the active site.

std_msgs/Header header
string site               # the active site (empty: none loaded)
SiteTag[] tags            # every declared tag, surveyed or not
