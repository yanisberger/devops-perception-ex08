# Array of detections produced from one image frame
std_msgs/Header header

perception_msgs/Detection2D[] detections

# Source image size (useful for downstream re-projection)
int32 image_width
int32 image_height

# Inference time for this frame in milliseconds
float32 inference_time_ms
