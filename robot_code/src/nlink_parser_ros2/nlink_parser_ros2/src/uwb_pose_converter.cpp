/**
 * UWB Pose Converter Node
 * 
 * Converts LinkTrack messages to PoseWithCovarianceStamped for robot_localization EKF.
 * Automatically subscribes to both topics and uses whichever has data:
 *   - /nlink_linktrack_anchorframe0 (Anchor receives Tag positions)
 *   - /nlink_linktrack_tagframe0 (Tag reports its own position)
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nlink_parser_ros2_interfaces/msg/linktrack_anchorframe0.hpp>
#include <nlink_parser_ros2_interfaces/msg/linktrack_tagframe0.hpp>
#include <std_msgs/msg/bool.hpp>

using LinktrackAnchorframe0 = nlink_parser_ros2_interfaces::msg::LinktrackAnchorframe0;
using LinktrackTagframe0 = nlink_parser_ros2_interfaces::msg::LinktrackTagframe0;
using PoseWithCovarianceStamped = geometry_msgs::msg::PoseWithCovarianceStamped;

class UwbPoseConverter : public rclcpp::Node
{
public:
    UwbPoseConverter() : Node("uwb_pose_converter")
    {
        // Declare parameters
        this->declare_parameter("tag_id", 0);
        this->declare_parameter("frame_id", "map");
        this->declare_parameter("position_covariance", 0.1);
        this->declare_parameter("orientation_covariance", 999999.0);
        this->declare_parameter("x_offset", 0.0);
        this->declare_parameter("y_offset", 0.0);
        
        // Get parameters
        tag_id_ = this->get_parameter("tag_id").as_int();
        frame_id_ = this->get_parameter("frame_id").as_string();
        pos_cov_ = this->get_parameter("position_covariance").as_double();
        ori_cov_ = this->get_parameter("orientation_covariance").as_double();
        x_offset_ = this->get_parameter("x_offset").as_double();
        y_offset_ = this->get_parameter("y_offset").as_double();
        
        // QoS settings - use BestEffort (ROS2 standard for sensor data)
        // This matches both the nlink driver AND robot_localization (EKF) expectations
        rclcpp::QoS qos(10);
        qos.best_effort();
        
        // Subscribe to BOTH topics - use whichever has data
        // Use relative topic names to support namespaces
        anchorframe_sub_ = this->create_subscription<LinktrackAnchorframe0>(
            "nlink_linktrack_anchorframe0",
            qos,
            std::bind(&UwbPoseConverter::anchorframe_callback, this, std::placeholders::_1)
        );
        
        tagframe_sub_ = this->create_subscription<LinktrackTagframe0>(
            "nlink_linktrack_tagframe0",
            qos,
            std::bind(&UwbPoseConverter::tagframe_callback, this, std::placeholders::_1)
        );
        
        // Subscribe to /HIL_uwb_pose topic
        hil_uwb_pose_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/HIL_uwb_pose",
            qos,
            std::bind(&UwbPoseConverter::hil_uwb_pose_callback, this, std::placeholders::_1)
        );
        
        // Publishers - both use BestEffort for compatibility with EKF and visualization
        pose_pub_ = this->create_publisher<PoseWithCovarianceStamped>("/uwb_pose", qos);
        pose_viz_pub_ = this->create_publisher<PoseWithCovarianceStamped>("/uwb_pose_viz", qos);
        
        RCLCPP_INFO(this->get_logger(), 
            "UWB Pose Converter started. Listening to both anchorframe0 and tagframe0. "
            "tag_id=%d, frame=%s, pos_cov=%.3f, x_offset=%.3f, y_offset=%.3f",
            tag_id_, frame_id_.c_str(), pos_cov_, x_offset_, y_offset_);
    }

private:
    void publish_pose(double x, double y, double z)
    {
        if (!hil_uwb_pose_enabled_)
        {
            RCLCPP_WARN(this->get_logger(), "Publishing disabled by /HIL_uwb_pose topic.");
            return;
        }

        // Apply configured offsets so that (x_offset, y_offset) becomes the new (0,0)
        x -= x_offset_;
        y -= y_offset_;

        auto pose_msg = std::make_unique<PoseWithCovarianceStamped>();
        pose_msg->header.stamp = this->now();
        pose_msg->header.frame_id = frame_id_;

        pose_msg->pose.pose.position.x = x;
        pose_msg->pose.pose.position.y = y;
        pose_msg->pose.pose.position.z = z;

        // Identity quaternion (UWB doesn't provide orientation)
        pose_msg->pose.pose.orientation.x = 0.0;
        pose_msg->pose.pose.orientation.y = 0.0;
        pose_msg->pose.pose.orientation.z = 0.0;
        pose_msg->pose.pose.orientation.w = 1.0;

        // Covariance matrix (6x6, row-major)
        std::fill(pose_msg->pose.covariance.begin(), pose_msg->pose.covariance.end(), 0.0);
        pose_msg->pose.covariance[0] = pos_cov_;    // x variance
        pose_msg->pose.covariance[7] = pos_cov_;    // y variance
        pose_msg->pose.covariance[14] = 999999.0;   // z variance (don't trust)
        pose_msg->pose.covariance[21] = 999999.0;   // roll variance (don't trust)
        pose_msg->pose.covariance[28] = 999999.0;   // pitch variance (don't trust)
        pose_msg->pose.covariance[35] = ori_cov_;   // yaw variance (don't trust)

        // Publish to /uwb_pose_viz regardless of /HIL_uwb_pose
        pose_viz_pub_->publish(*pose_msg);

        // Publish to /uwb_pose only if enabled
        if (hil_uwb_pose_enabled_)
        {
            pose_pub_->publish(std::move(pose_msg));
        }
    }

    void tagframe_callback(const LinktrackTagframe0::SharedPtr msg)
    {
        // Tag directly reports its own position
        if (!logged_tagframe_) {
            RCLCPP_INFO(this->get_logger(), "Receiving data from tagframe0 (Tag mode)");
            logged_tagframe_ = true;
        }
        publish_pose(
            static_cast<double>(msg->pos_3d[0]),
            static_cast<double>(msg->pos_3d[1]),
            static_cast<double>(msg->pos_3d[2])
        );
    }

    void anchorframe_callback(const LinktrackAnchorframe0::SharedPtr msg)
    {
        // Check if we have any nodes (tags)
        if (msg->nodes.empty()) {
            return;
        }
        
        if (!logged_anchorframe_) {
            RCLCPP_INFO(this->get_logger(), "Receiving data from anchorframe0 (Anchor mode)");
            logged_anchorframe_ = true;
        }
        
        // Find the tag we're tracking
        const nlink_parser_ros2_interfaces::msg::LinktrackTag* tag = nullptr;
        
        if (tag_id_ < static_cast<int>(msg->nodes.size())) {
            tag = &msg->nodes[tag_id_];
        } else {
            // Search by ID
            for (const auto& node : msg->nodes) {
                if (node.id == tag_id_) {
                    tag = &node;
                    break;
                }
            }
        }
        
        if (tag == nullptr) {
            return;
        }
        
        publish_pose(
            static_cast<double>(tag->pos_3d[0]),
            static_cast<double>(tag->pos_3d[1]),
            static_cast<double>(tag->pos_3d[2])
        );
    }
    
    void hil_uwb_pose_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        hil_uwb_pose_enabled_ = msg->data;
        RCLCPP_INFO(this->get_logger(), "Received /HIL_uwb_pose: %s", hil_uwb_pose_enabled_ ? "true" : "false");
    }

    rclcpp::Subscription<LinktrackAnchorframe0>::SharedPtr anchorframe_sub_;
    rclcpp::Subscription<LinktrackTagframe0>::SharedPtr tagframe_sub_;
    rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<PoseWithCovarianceStamped>::SharedPtr pose_viz_pub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hil_uwb_pose_sub_;
    
    int tag_id_;
    std::string frame_id_;
    double pos_cov_;
    double ori_cov_;
    double x_offset_;
    double y_offset_;
    bool logged_tagframe_ = false;
    bool logged_anchorframe_ = false;
    bool hil_uwb_pose_enabled_ = true;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<UwbPoseConverter>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
