UGV LiDAR Processing Node
Purpose
Provides an independent LiDAR-based clustering system for obstacle detection and visualization.
Subscribed Topics
/scan (sensor_msgs/LaserScan)
Published Topics
/visualization_markers (visualization_msgs/MarkerArray)
Algorithm
Polar → Cartesian conversion
Euclidean clustering
Cluster threshold: 0.25m
Min cluster size: 5 points
Why This Exists
Redundant perception pipeline
Improved RViz visualization
Debugging support for field testing
Competition robustness
