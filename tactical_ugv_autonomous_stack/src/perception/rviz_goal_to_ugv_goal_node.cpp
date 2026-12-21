// Lets a user click a goal directly in RViz instead of relying on the autonomous goal_generation
// binary. Subscribes to RViz's "2D Goal Pose" tool output (config/octomap.rviz already configures
// rviz_default_plugins/SetGoal, publishing geometry_msgs::msg::PoseStamped on /goal_pose, in
// RViz's Fixed Frame -- which is "odom", matching the frame goal_generation_bridge already uses
// for /ugv/goal) and republishes just the position as geometry_msgs::msg::PointStamped on
// /ugv/goal. That's the same topic/type path_planner_bridge's run_goal_from_server() already
// consumes (src/legacy_bridge_node.cpp), so nothing downstream needs to know or care whether a
// goal came from goal_generation or a mouse click. Orientation is intentionally dropped --
// run_goal_from_server() only ever reads msg.point.x/y/z.
//
// This node is meant to run INSTEAD OF goal_generation/goal_generation_bridge, selected via the
// `manual_goal` launch argument in bridge_nodes.launch.py -- not alongside them.

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

class RvizGoalToUgvGoal : public rclcpp::Node
{
public:
	RvizGoalToUgvGoal()
	: Node("rviz_goal_to_ugv_goal")
	{
		this->declare_parameter<std::string>("rviz_goal_topic", "/goal_pose");
		this->declare_parameter<std::string>("ugv_goal_topic", "/ugv/goal");
		// Must match the legacy planners' MAP_RESOLUTION (path_planner/include/LPAstar.h).
		this->declare_parameter<double>("map_resolution", 0.2);
		// Height the goal is placed at (LegacyPose/LPA* vertical axis = z). RViz's "2D Goal Pose"
		// always gives z=0, which LPA* rounds to vertical layer 0 -- a layer it force-marks as
		// occupied (LPAstar.cpp's boundary ring: z == 0 is an obstacle), so every clicked goal was
		// rejected with "Goal is occupied!" and no path was ever produced. 0.2m puts the goal on
		// layer 1, the same layer the vehicle's own start sits on (zed_odom_to_legacy_pose adds
		// +0.2m to z, so zstart = round((odom_z + 0.2)/0.2) = 1).
		this->declare_parameter<double>("goal_height_m", 0.2);
		// Must match zed_odom_to_legacy_pose's / octomap_to_voxelmap's values.
		this->declare_parameter<double>("grid_origin_offset_x_m", 1.1);
		this->declare_parameter<double>("grid_origin_offset_y_m", 0.1);

		map_resolution_ = this->get_parameter("map_resolution").as_double();
		grid_origin_offset_x_m_ = this->get_parameter("grid_origin_offset_x_m").as_double();
		grid_origin_offset_y_m_ = this->get_parameter("grid_origin_offset_y_m").as_double();
		goal_height_m_ = this->get_parameter("goal_height_m").as_double();

		const std::string rviz_goal_topic = this->get_parameter("rviz_goal_topic").as_string();
		const std::string ugv_goal_topic = this->get_parameter("ugv_goal_topic").as_string();

		goal_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(
			ugv_goal_topic, rclcpp::QoS(10));

		rviz_goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
			rviz_goal_topic, rclcpp::QoS(10),
			[this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {on_rviz_goal(msg);});

		RCLCPP_INFO(get_logger(), "Subscribed to [%s], publishing goal on [%s] -- click a \"2D Goal "
			"Pose\" in RViz to set path_planner's target.", rviz_goal_topic.c_str(),
			ugv_goal_topic.c_str());
	}

private:
	void on_rviz_goal(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
	{
		geometry_msgs::msg::PointStamped out;
		out.header.stamp = this->now();
		out.header.frame_id = "odom";
		// Apply the same frame shifts zed_odom_to_legacy_pose applies to /ugv/pose, so the goal and
		// the start live in the same legacy grid frame: x + grid origin offset, y + 1 cell + grid
		// origin offset, z fixed height.
		out.point.x = msg->pose.position.x + grid_origin_offset_x_m_;
		out.point.y = msg->pose.position.y + map_resolution_ + grid_origin_offset_y_m_;
		out.point.z = goal_height_m_;

		// The legacy planning grid only spans [0, 100*res) on both horizontal axes in the shifted
		// grid frame (the start pose sits at the grid origin offset inside it), with a
		// forced-occupied boundary ring at index 0 and 99. Anything
		// outside the interior would be rejected as occupied or, if negative, index out of bounds
		// inside LPA* (no bounds checks there). Reject it here instead.
		const double lo = map_resolution_;
		const double hi = 98.0 * map_resolution_;
		if (out.point.x < lo || out.point.x > hi || out.point.y < lo || out.point.y > hi) {
			RCLCPP_WARN(get_logger(),
				"Ignoring goal (%.2f, %.2f) [odom]: outside the planning grid. Goals must be "
				"within x in [%.2f, %.2f] m and y in [%.2f, %.2f] m of the start pose.",
				msg->pose.position.x, msg->pose.position.y,
				lo - grid_origin_offset_x_m_, hi - grid_origin_offset_x_m_,
				lo - map_resolution_ - grid_origin_offset_y_m_,
				hi - map_resolution_ - grid_origin_offset_y_m_);
			return;
		}

		RCLCPP_INFO(get_logger(), "Publishing goal (%.2f, %.2f, %.2f) [legacy grid frame]",
			out.point.x, out.point.y, out.point.z);
		goal_pub_->publish(out);
	}

	double map_resolution_{0.2};
	double goal_height_m_{0.2};
	double grid_origin_offset_x_m_{1.1};
	double grid_origin_offset_y_m_{0.1};

	rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr rviz_goal_sub_;
	rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr goal_pub_;
};

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<RvizGoalToUgvGoal>());
	rclcpp::shutdown();
	return 0;
}
