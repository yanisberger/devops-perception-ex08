# Single 2D object detection result
std_msgs/Header header

# Bounding box (pixel coordinates, top-left origin)
int32 x_min
int32 y_min
int32 x_max
int32 y_max

# Class info
string class_name
int32  class_id

# Confidence in [0, 1]
float32 confidence
