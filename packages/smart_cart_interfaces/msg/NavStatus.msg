# Status of the navigation state machine (navigation_node, 2 Hz).
string mode                    # IDLE | FOLLOW | STOP | MANUAL | SUMMON
bool target_visible            # UWB tag heard within the last second
float32 cart_x                 # cart position in odom [m]
float32 cart_y
float32 distance_travelled     # since start [m]
