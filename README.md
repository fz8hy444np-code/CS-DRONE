UGV LiDAR Processing Node
# Overview
The UGV LiDAR Processing Node provides an independent LiDAR-based clustering pipeline for obstacle detection and visualization on the UGV platform.
This node operates separately from the primary obstacle detection system to improve redundancy, visualization clarity, and debugging capability during field testing and competition runs.
# Purpose
- Provide a secondary obstacle detection method
- Improve visualization in RViz
- Enable easier debugging during integration and field testing
- Increase overall system robustness for competition
# Subscribed Topics
/scan	sensor_msgs/LaserScan	
*Raw LiDAR scan data from the RPLiDAR driver*
# Published Topics
Topic	Message Type	Description
/visualization_markers	visualization_msgs/MarkerArray	*Clustered obstacle markers for RViz visualization*
# Algorithm
The node performs lightweight 2D geometric processing optimized for real-time performance on the Jetson Nano.
# Processing Steps
**Polar → Cartesian Conversion**, Converts LiDAR range measurements into 2D Cartesian points.
**Euclidean Clustering**, Groups neighboring points based on spatial proximity.
**Cluster Filtering**, 
- Cluster threshold: 0.25 meters
- Minimum cluster size: 5 points
*Range filtering applied to remove noise*
**Centroid Estimation**
*Computes the center of each detected obstacle cluster.*
**Marker Publishing**
*Publishes visualization markers for each detected obstacle.*
# Why This Node Exists
- ✅ Provides a redundant perception pipeline
- ✅ Improves RViz obstacle visualization
- ✅ Supports rapid debugging during field testing
- ✅ Enhances competition robustness through independent detection
# Performance Considerations
- O(n) clustering complexity
- No heavy PCL usage
- Designed for real-time execution on NVIDIA Jetson Nano
- Low CPU overhead
