# Ranges from the user's UWB tag to the four anchors on the cart.
# Anchor positions (base_link, metres) are in smart_cart_navigation/person_filter.py:
#   0 front-left, 1 front-right, 2 rear-left, 3 rear-right
# header.stamp = time of the measurement; a follower uses it to tell a new
# measurement from one it has already filtered.
std_msgs/Header header
float32[4] ranges
