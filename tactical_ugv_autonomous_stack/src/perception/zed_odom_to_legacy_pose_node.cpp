// Translates zed_slam's odometry (/odom) into the LegacyPose the four legacy-bridge nodes
// expect on /ugv/pose (see src/legacy_bridge_node.cpp's pose_topic default and
// msg/LegacyPose.msg's 18-float layout, a leftover quadrotor state vector: position, velocity,
// acceleration, jerk, roll/pitch/yaw, and body angular rates).
//
// Field usage audit across the four legacy consumers (goal_generation.cpp, LPAstar.cpp,
// constraint.cpp, f_mpc_communication.cpp/f_mpc_trajectory.cpp/f_mpc_feedback_linearization.cpp):
// x,y,z (position), phi,theta,psi (full Euler orientation), dx,dy,dz (velocity), and omega3
// (yaw rate) are all read by at least one consumer. ddx..dddz (accel/jerk) and omega1/omega2
// (roll/pitch rate) are never read by anything -- dead quadrotor-era fields kept only because
// the wire format is a fixed 18-float array -- so they are zero-filled below intentionally.
//
// Velocity source: zed_slam's /odom twist (ZED SDK GEN_3 tracking, IMU-fused), which is in the
// camera body frame (child_frame_id). It is rotated into the odom (world) frame here with the
// pose orientation, because the consumers use world-frame velocity: constraint_generation and
// fmpc_uncut apply the same world-frame axis remap to position and velocity (constraint.cpp's
// X0[0]=y,X0[1]=-x and V0[0]=dy,V0[1]=-dx), and f_mpc_feedback_linearization.cpp recovers body
// velocity with vx=xdot*cos(psi)+ydot*sin(psi), which only makes sense if xdot,ydot are world-frame.
// omega3 is the z component of the world-frame angular velocity (yaw rate). No finite-differencing.

#include <algorithm>
#include <cmath>
#include <memory>
#include <tuple>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tactical_ugv_autonomous_stack/msg/legacy_pose.hpp"

class ZedOdomToLegacyPose : public rclcpp::Node
{
public:
	ZedOdomToLegacyPose()
	: Node("zed_odom_to_legacy_pose")
	{
		this->declare_parameter<std::string>("odom_topic", "/odom");
		this->declare_parameter<std::string>("pose_topic", "/ugv/pose");
		// Grid-origin offset (see on_odom): where the vehicle's odom start sits inside the legacy
		// planning grid. Must match octomap_to_voxelmap's and rviz_goal_to_ugv_goal's values --
		// bridge_nodes.launch.py passes the same launch arguments to all three.
		this->declare_parameter<double>("grid_origin_offset_x_m", 1.1);
		this->declare_parameter<double>("grid_origin_offset_y_m", 0.1);
		grid_origin_offset_x_m_ = this->get_parameter("grid_origin_offset_x_m").as_double();
		grid_origin_offset_y_m_ = this->get_parameter("grid_origin_offset_y_m").as_double();

		const std::string odom_topic = this->get_parameter("odom_topic").as_string();
		const std::string pose_topic = this->get_parameter("pose_topic").as_string();

		pose_pub_ = this->create_publisher<tactical_ugv_autonomous_stack::msg::LegacyPose>(
			pose_topic, rclcpp::QoS(10));

		odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
			odom_topic, rclcpp::QoS(10),
			[this](const nav_msgs::msg::Odometry::SharedPtr msg) {on_odom(msg);});

		RCLCPP_INFO(get_logger(), "Subscribed to [%s], publishing LegacyPose on [%s] "
			"(grid origin offset x=%.2f m, y=%.2f m)", odom_topic.c_str(), pose_topic.c_str(),
			grid_origin_offset_x_m_, grid_origin_offset_y_m_);
	}

private:
	void on_odom(const nav_msgs::msg::Odometry::SharedPtr msg)
	{
		tactical_ugv_autonomous_stack::msg::LegacyPose out;
		out.header = msg->header;

		// y/z get a +0.2m (one legacy MAP_RESOLUTION cell, see path_planner/include/LPAstar.h)
		// offset here, matching the -kResolution shift octomap_to_voxelmap_node.cpp applies to its
		// own i/k (horizontal) world-sample points. The legacy binaries convert pose to a voxel
		// index with a bare round(pose/MAP_RESOLUTION) -- no offset of their own (LPAstar.cpp:
		// xstart from pose_recv[1]=this y, zstart from pose_recv[2]=this z) -- so without this, the
		// vehicle's true start (odom (0,0,0)) always rounds to voxel index (0,*,0), landing exactly
		// on octomap_to_voxelmap's forced-occupied i=0/k=0 boundary ring and making path_planner
		// permanently see its own start cell as an obstacle. This shifts it to voxel (1,*,1)
		// instead -- one cell inside the boundary. NOTE: z is the VERTICAL axis (LPA*'s maze[z],
		// height 30); x is horizontal (LPA* ystart) and is NOT shifted -- LPA* only keeps it off
		// the boundary via its own max(MAP_RESOLUTION, x) clamp. The z shift keeps zstart on
		// layer 1, since LPA* force-marks vertical layer 0 as occupied. rviz_goal_to_ugv_goal
		// applies the matching shifts to manually clicked goals.
		//
		// Grid-origin offset (grid_origin_offset_x_m / _y_m, on top of the +0.2 y cell above):
		// without it the odom start (0,0) sits exactly on a grid-cell CORNER at the map's lower x
		// edge. A few mm of odometry noise then flips the start cell between 1 (path starts 0.1m
		// ahead) and 0 (path starts 0.1m BEHIND the car, inside the forced-occupied boundary
		// ring), and fmpc_uncut plans a reverse move that control_sequence_to_ackermann clamps to
		// 0 speed. The defaults (x 1.1m, y 0.1m) put the start at the centre of cell (6, 1) under
		// octomap_to_voxelmap's/husky_astar's convention (cell i centred at (i-0.5)*res), with
		// ~1m of mappable space behind the vehicle. octomap_to_voxelmap shifts its world sample
		// points back by the same amounts, so every voxel still holds the same real-world point
		// relative to the pose -- the whole legacy grid frame just moves.
		out.x = msg->pose.pose.position.x + grid_origin_offset_x_m_;
		out.y = msg->pose.pose.position.y + 0.2 + grid_origin_offset_y_m_;
		out.z = msg->pose.pose.position.z + 0.2;

		const auto & q = msg->pose.pose.orientation;
		const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
		const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
		out.phi = std::atan2(sinr_cosp, cosr_cosp);

		double sinp = 2.0 * (q.w * q.y - q.z * q.x);
		sinp = std::clamp(sinp, -1.0, 1.0);
		out.theta = std::asin(sinp);

		const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
		const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
		out.psi = std::atan2(siny_cosp, cosy_cosp);

		// Velocity: zed_slam's SDK twist (IMU-fused VIO). Per the nav_msgs/Odometry convention it is
		// expressed in child_frame_id (the camera body frame: x forward, y left, z up), so rotate
		// it into the odom (world) frame with the pose orientation. The consumers need world-frame
		// velocity (constraint.cpp's V0[0]=dy,V0[1]=-dx and f_mpc_feedback_linearization.cpp's
		// vx=xdot*cos(psi)+ydot*sin(psi)). The grid-origin offset above is a pure translation, so
		// it doesn't affect velocity.
		const auto & vl = msg->twist.twist.linear;
		const auto & va = msg->twist.twist.angular;
		const auto [vx_w, vy_w, vz_w] = rotate_body_to_world(q, vl.x, vl.y, vl.z);
		out.dx = vx_w;
		out.dy = vy_w;
		out.dz = vz_w;
		// Yaw rate = z component of the world-frame angular velocity.
		out.omega3 = std::get<2>(rotate_body_to_world(q, va.x, va.y, va.z));

		// Heading sanity check: a car's heading follows its direction of travel, so while moving
		// (> 0.3 m/s) psi should match atan2(dy, dx) (or differ by ~pi when reversing). A large
		// mismatch means the yaw reaching the planner is wrong (last run: planner psi ~0.00 while
		// the odometry track turned through ~0.4 rad).
		{
			const double speed = std::hypot(out.dx, out.dy);
			if (speed > 0.3) {
				const double travel = std::atan2(out.dy, out.dx);
				const double err = std::atan2(std::sin(out.psi - travel), std::cos(out.psi - travel));
				const double err_rev = std::atan2(std::sin(err - M_PI), std::cos(err - M_PI));
				if (std::min(std::fabs(err), std::fabs(err_rev)) > 0.3) {
					RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
						"HEADING_MISMATCH psi=%.3f travel_dir=%.3f err=%.3f speed=%.2f (x=%.2f y=%.2f)",
						out.psi, travel, err, speed, out.x, out.y);
				}
			}
		}

		out.ddx = out.ddy = out.ddz = 0.0;
		out.dddx = out.dddy = out.dddz = 0.0;
		out.omega1 = out.omega2 = 0.0;

		pose_pub_->publish(out);
	}

	// v_world = R(q) * v_body, with v' = v + 2w(u x v) + 2u x (u x v), u = (q.x, q.y, q.z).
	static std::tuple<double, double, double> rotate_body_to_world(
		const geometry_msgs::msg::Quaternion & q, double vx, double vy, double vz)
	{
		const double tx = 2.0 * (q.y * vz - q.z * vy);
		const double ty = 2.0 * (q.z * vx - q.x * vz);
		const double tz = 2.0 * (q.x * vy - q.y * vx);
		return {
			vx + q.w * tx + (q.y * tz - q.z * ty),
			vy + q.w * ty + (q.z * tx - q.x * tz),
			vz + q.w * tz + (q.x * ty - q.y * tx)};
	}

	double grid_origin_offset_x_m_{1.1};
	double grid_origin_offset_y_m_{0.1};

	rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
	rclcpp::Publisher<tactical_ugv_autonomous_stack::msg::LegacyPose>::SharedPtr pose_pub_;
};

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<ZedOdomToLegacyPose>());
	rclcpp::shutdown();
	return 0;
}
