// Translates fmpc_uncut's planned control sequence (/ugv/control_sequence, [vx, delta_f] per
// horizon step -- see msg/ControlSequence.msg and f_mpc_feedback_linearization.cpp's v_k for
// where those values actually come from) into the f1tenth stack's actuation command on /drive
// (ackermann_msgs/AckermannDriveStamped), which /ackermann_mux arbitrates (priority 10) against
// the joystick's /teleop (priority 100, the vehicle's only safety override -- there is no
// separate e-stop) before it reaches the VESC.
//
// Only data[k*m] (vx) and data[k*m+1] (delta_f) are used -- segment 0 / horizon-step k of the flat
// layout data[j*(T*m)+i*m+k], with k = command_step_index (default 0, the receding-horizon "apply
// now" command). Step 0 is x_1 = A*x_0 + B*lambda_0, i.e. only one 0.1s acceleration step away from
// the measured speed, so from rest it is a small fraction of the planned cruise speed; a later step
// (2-3) commands the speed the plan actually ramps up to. The index is clamped to the data received. num_segments/
// horizon/control_dim on the message are always 0 (see legacy_bridge_node.cpp), so a stride
// can't be computed from the message itself; m=2 is hardcoded here to match System_params.txt.
//
// Two safety mechanisms live in this node, both independent of the mux's own 0.2s timeout:
//   - max_speed_mps / [min,max]_steering_angle_rad clamp every command before publishing. vx has
//     NO bound anywhere else in the pipeline (unlike delta_f, which the solver bounds at
//     delta_f_max=0.5 rad -- looser than this vehicle's real servo saturation, so that bound
//     can't be trusted here either). The steering bound is asymmetric because the real limit is:
//     ackermann_to_vesc_node's steering_angle_to_servo_gain/offset (vesc.yaml, f1tenth_ws) map
//     delta_f to a servo value that vesc_driver_node then clips to [servo_min, servo_max]
//     (vesc.yaml: 0.15/0.85) -- inverting that mapping gives delta_f in
//     [-0.26337, 0.31351] rad, not a symmetric range. min/max_steering_angle_rad below (-0.26,
//     0.31) sit just inside those exact bounds so this node's own clamp fires first/instead of
//     vesc_driver_node's silent downstream clip. joy_teleop.yaml's drive-steering_angle
//     scale/offset (f1tenth_ws) must be kept mapping onto this same [-0.26, 0.31] range for the
//     joystick path, since that path bypasses this node's clamp entirely.
//   - A wall timer republishes the latest clamped command at publish_rate_hz (well above the
//     mux's 5Hz/0.2s requirement, since control_sequence's own update rate depends on how fast
//     fmpc_uncut replans and isn't guaranteed to keep the mux's input fresh on its own), and
//     falls back to a safe-stop (speed=0, steering_angle=0) if no new control_sequence message
//     has arrived within command_stale_timeout_sec.
//
// Sign convention (verified on the vehicle): the bicycle-model delta_f > 0 is a left turn, and
// AckermannDriveStamped steering_angle > 0 is also a left turn here (joystick + steering turns
// the car left), so delta_f is passed through unchanged. A previous negation reversed every MPC
// steer command and, because it was applied after the clamp, mirrored the asymmetric servo window.

#include <algorithm>
#include <memory>
#include <mutex>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "tactical_ugv_autonomous_stack/msg/control_sequence.hpp"

namespace
{
constexpr size_t kControlDim = 2;  // [vx, delta_f] -- must match quadrotor.m in System_params.txt
}  // namespace

class ControlSequenceToAckermann : public rclcpp::Node
{
public:
	ControlSequenceToAckermann()
	: Node("control_sequence_to_ackermann")
	{
		this->declare_parameter<std::string>("control_sequence_topic", "/ugv/control_sequence");
		this->declare_parameter<std::string>("drive_topic", "/drive");
		this->declare_parameter<double>("max_speed_mps", 1.0);
		this->declare_parameter<double>("min_steering_angle_rad", -0.26);
		this->declare_parameter<double>("max_steering_angle_rad", 0.31);
		this->declare_parameter<double>("command_stale_timeout_sec", 0.5);
		this->declare_parameter<double>("publish_rate_hz", 20.0);
		this->declare_parameter<int>("command_step_index", 0);
		// MPC step length (delta_t in MPC_params.txt) and steps per segment (T), for playing the plan over time
		this->declare_parameter<double>("plan_dt", 0.1);
		this->declare_parameter<int>("plan_horizon_steps", 10);

		const std::string control_sequence_topic = this->get_parameter("control_sequence_topic").as_string();
		const std::string drive_topic = this->get_parameter("drive_topic").as_string();
		max_speed_mps_ = this->get_parameter("max_speed_mps").as_double();
		min_steering_angle_rad_ = this->get_parameter("min_steering_angle_rad").as_double();
		max_steering_angle_rad_ = this->get_parameter("max_steering_angle_rad").as_double();
		command_stale_timeout_sec_ = this->get_parameter("command_stale_timeout_sec").as_double();
		const double publish_rate_hz = this->get_parameter("publish_rate_hz").as_double();
		command_step_index_ = static_cast<size_t>(std::max<int64_t>(0, this->get_parameter("command_step_index").as_int()));
		plan_dt_ = std::max(1e-3, this->get_parameter("plan_dt").as_double());
		plan_horizon_steps_ = static_cast<size_t>(std::max<int64_t>(1, this->get_parameter("plan_horizon_steps").as_int()));

		drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
			drive_topic, rclcpp::QoS(1));

		control_sub_ = this->create_subscription<tactical_ugv_autonomous_stack::msg::ControlSequence>(
			control_sequence_topic, rclcpp::QoS(1),
			[this](const tactical_ugv_autonomous_stack::msg::ControlSequence::SharedPtr msg) {on_control(msg);});

		const auto period = std::chrono::duration<double>(1.0 / publish_rate_hz);
		timer_ = this->create_wall_timer(
			std::chrono::duration_cast<std::chrono::nanoseconds>(period),
			[this]() {on_timer();});

		RCLCPP_INFO(get_logger(),
			"Subscribed to [%s], publishing AckermannDriveStamped on [%s] at %.1f Hz "
			"(max_speed_mps=%.2f, steering_angle_rad=[%.2f, %.2f], stale_timeout=%.2fs)",
			control_sequence_topic.c_str(), drive_topic.c_str(), publish_rate_hz,
			max_speed_mps_, min_steering_angle_rad_, max_steering_angle_rad_, command_stale_timeout_sec_);
	}

private:
	void on_control(const tactical_ugv_autonomous_stack::msg::ControlSequence::SharedPtr msg)
	{
		if (msg->data.size() < kControlDim) {
			RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
				"Received ControlSequence with data.size()=%zu, need at least %zu -- ignoring",
				msg->data.size(), kControlDim);
			return;
		}

		std::lock_guard<std::mutex> lock(mutex_);

		// A new plan is detected by a change in segment 0's [vx, delta_f] block only: fmpc_uncut
		// re-sends the same sequence at ~10 Hz and fills in later segments as they succeed within
		// an episode; neither should restart playback.
		const size_t seg0_len = std::min(msg->data.size(), plan_horizon_steps_*kControlDim);
		const bool new_plan = !have_command_ || plan_.size() < seg0_len ||
			!std::equal(msg->data.begin(), msg->data.begin() + seg0_len, plan_.begin());
		plan_.assign(msg->data.begin(), msg->data.end());
		if (new_plan) {
			plan_start_ = this->now();
			RCLCPP_INFO(get_logger(), "New plan: %zu steps, step-%zu command vx=%.2f delta_f=%.3f",
				plan_.size()/kControlDim, command_step_index_,
				plan_.size() > command_step_index_*kControlDim + 1 ? plan_[command_step_index_*kControlDim] : 0.0,
				plan_.size() > command_step_index_*kControlDim + 1 ? plan_[command_step_index_*kControlDim + 1] : 0.0);
		}
		last_msg_time_ = this->now();
		have_command_ = true;
	}

	void on_timer()
	{
		double speed = 0.0;
		double steering_angle = 0.0;

		{
			std::lock_guard<std::mutex> lock(mutex_);
			const rclcpp::Time now = this->now();
			const bool fresh = have_command_ &&
				(now - last_msg_time_).seconds() <= command_stale_timeout_sec_;
			if (fresh) {
				// Play the plan over time: step k advances every plan_dt since the plan arrived,
				// starting at command_step_index, across the segment-major layout (segment j, step i
				// -> index j*T + i; the MPC segments are chained, so this runs on into segment 1, ...).
				// Previously step command_step_index was held until the next plan, so one steering
				// value was applied for the whole replan interval (~5 s -> a 180-degree loop).
				const double elapsed = std::max(0.0, (now - plan_start_).seconds());
				const size_t k = command_step_index_ + static_cast<size_t>(elapsed/plan_dt_);
				const size_t n_steps = plan_.size()/kControlDim;
				if (k < n_steps) {
					const double raw_vx = plan_[k*kControlDim];
					const double raw_delta_f = plan_[k*kControlDim + 1];
					speed = std::clamp(raw_vx, 0.0, max_speed_mps_);
					// No sign flip: MPC delta_f > 0 is a left turn (CCW yaw in the ZED odom frame) and
					// AckermannDrive steering_angle > 0 is a left turn on this vehicle (verified: joystick +
					// steering turns the car left). The clamp is the servo-safe [-0.26, 0.31] window.
					steering_angle = std::clamp(raw_delta_f, min_steering_angle_rad_, max_steering_angle_rad_);
				}
				// else: past the end of the plan -- safe stop (0, 0) until a new plan arrives.
				RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 500,
					"plan step k=%zu/%zu (t=%.2fs) vx=%.2f delta_f=%.3f", k, n_steps, elapsed, speed, steering_angle);
			}
			// else: stale or never received -- publish the safe-stop zeroed above.
		}

		ackermann_msgs::msg::AckermannDriveStamped out;
		out.header.stamp = this->now();
		out.drive.speed = static_cast<float>(speed);
		out.drive.steering_angle = static_cast<float>(steering_angle);
		drive_pub_->publish(out);
	}

	double max_speed_mps_;
	size_t command_step_index_{0};
	double min_steering_angle_rad_;
	double max_steering_angle_rad_;
	double command_stale_timeout_sec_;

	double plan_dt_{0.1};
	size_t plan_horizon_steps_{10};

	std::mutex mutex_;
	std::vector<double> plan_;  // latest control sequence, flattened [vx, delta_f] per step, segment-major
	rclcpp::Time plan_start_;   // when the current plan (segment 0 block) first arrived
	rclcpp::Time last_msg_time_;
	bool have_command_{false};

	rclcpp::Subscription<tactical_ugv_autonomous_stack::msg::ControlSequence>::SharedPtr control_sub_;
	rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
	rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<ControlSequenceToAckermann>());
	rclcpp::shutdown();
	return 0;
}
