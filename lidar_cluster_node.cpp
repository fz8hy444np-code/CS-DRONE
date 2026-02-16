#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <cmath>
#include <vector>

struct Point2D {
    float x;
    float y;
};

class LidarClusterNode : public rclcpp::Node
{
public:
    LidarClusterNode() : Node("lidar_cluster_node")
    {
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", 10,
            std::bind(&LidarClusterNode::scanCallback, this, std::placeholders::_1));

        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/visualization_markers", 10);
    }

private:

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
    {
        std::vector<Point2D> points;

        // Convert to Cartesian
        for (size_t i = 0; i < msg->ranges.size(); i++)
        {
            float r = msg->ranges[i];
            if (r < 0.2 || r > 8.0) continue;

            float angle = msg->angle_min + i * msg->angle_increment;
            Point2D p;
            p.x = r * cos(angle);
            p.y = r * sin(angle);
            points.push_back(p);
        }

        auto clusters = clusterPoints(points);
        publishMarkers(clusters);
    }

    std::vector<std::vector<Point2D>> clusterPoints(const std::vector<Point2D>& points)
    {
        std::vector<std::vector<Point2D>> clusters;
        std::vector<Point2D> current_cluster;

        const float cluster_threshold = 0.25;

        for (size_t i = 0; i < points.size(); i++)
        {
            if (i == 0)
            {
                current_cluster.push_back(points[i]);
                continue;
            }

            float dx = points[i].x - points[i-1].x;
            float dy = points[i].y - points[i-1].y;
            float dist = sqrt(dx*dx + dy*dy);

            if (dist < cluster_threshold)
            {
                current_cluster.push_back(points[i]);
            }
            else
            {
                if (current_cluster.size() > 5)
                    clusters.push_back(current_cluster);

                current_cluster.clear();
                current_cluster.push_back(points[i]);
            }
        }

        return clusters;
    }

    void publishMarkers(const std::vector<std::vector<Point2D>>& clusters)
    {
        visualization_msgs::msg::MarkerArray marker_array;

        for (size_t i = 0; i < clusters.size(); i++)
        {
            float cx = 0, cy = 0;
            for (auto& p : clusters[i])
            {
                cx += p.x;
                cy += p.y;
            }
            cx /= clusters[i].size();
            cy /= clusters[i].size();

            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "laser_frame";
            marker.header.stamp = this->now();
            marker.ns = "obstacles";
            marker.id = i;
            marker.type = visualization_msgs::msg::Marker::SPHERE;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.position.x = cx;
            marker.pose.position.y = cy;
            marker.pose.position.z = 0.0;
            marker.scale.x = 0.5;
            marker.scale.y = 0.5;
            marker.scale.z = 0.5;
            marker.color.a = 1.0;
            marker.color.r = 1.0;
            marker.color.g = 0.0;
            marker.color.b = 0.0;

            marker_array.markers.push_back(marker);
        }

        marker_pub_->publish(marker_array);
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarClusterNode>());
    rclcpp::shutdown();
    return 0;
}
