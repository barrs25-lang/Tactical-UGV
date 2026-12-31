// ROS2 port of the Husky GNC stack's 2D A* path planner (Husky_tactical_gnc, gnc_p3/src/astar.cpp),
// used in place of the legacy UAV-derived LPA* binary (path_planner/build/path_planner) and its
// path_planner_bridge. Selected via the `planner` launch argument in bridge_nodes.launch.py.
//
// The search itself -- generateheuristic() (Euclidean h scaled by (1-b), wall-distance kappa edge
// weight), calculate_kappa(), and the 4-connected astar()/tracePath() -- is carried over from
// astar.cpp unchanged except where noted inline ("PORT:"). Only the I/O is new:
//
//   Husky (ROS1)                                   This node (ROS2)
//   /obstacle_map PointCloud2 (voxel indices)      /ugv/map    VoxelMap (100x30x100 @ 0.2m)
//   /odometry/filtered Odometry                    /ugv/pose   LegacyPose
//   goal hardcoded in the constructor              /ugv/goal   PointStamped
//   /waypoints_viewer PointCloud2 (every 8th)      /ugv/path   nav_msgs/Path
//
// 3D -> 2D: Husky's own rule (astar.cpp updateOccupancyGrid) -- a column is blocked if ANY voxel in
// it is occupied; height is discarded. Only code 3 counts as occupied (same as the legacy planners;
// 0 = unknown is traversable). The forced-occupied boundary ring octomap_to_voxelmap writes at
// i/k = 0 and 99 therefore becomes a blocked border on the 2D grid.
//
// Frames: grid row i = VoxelMap i = world x, grid col j = VoxelMap k = world y, matching how
// octomap_to_voxelmap_node.cpp samples the octree (cell i <- x_world = (i - 0.5)*res, so world x in
// [(i-1)*res, i*res) maps to cell i). /ugv/pose and /ugv/goal carry a +res shift on y (see
// zed_odom_to_legacy_pose_node.cpp and rviz_goal_to_ugv_goal_node.cpp); that shift is removed
// before converting to cells and re-applied on the way out, so /ugv/path is in the same frame as
// /ugv/pose -- the frame fmpc_uncut compares it against, exactly as with the legacy planner.
// Husky's Height-1-x / Width-1-y flip was specific to that robot's map orientation and is dropped.
//
// Path order: the legacy LPA* builds newpath goal -> start (it traces searchtree back from mazegoal
// and appends mazestart last), but its send loop walks newpath from the end (newpath.end()[-3 - 3*i]
// in LPAstar.cpp), so fmpc_uncut has always received start -> goal. fmpc_uncut walks the path toward
// higher indices (find_new_waypoint, segment-goal loop), so start -> goal is required and is the
// default here (path_order:=start_first). goal_first makes fmpc_uncut believe it is already at the
// end of the path, collapsing every segment goal onto the last 1-2 cells next to the vehicle.

#include <algorithm>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <limits>
#include <set>
#include <stack>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tactical_ugv_autonomous_stack/msg/legacy_pose.hpp"
#include "tactical_ugv_autonomous_stack/msg/voxel_map.hpp"

namespace
{
constexpr int8_t kOccupied = 3;

// ---- Data structures, unchanged from astar.cpp ----
struct Params
{
	double a, b, c;
	float wall_dist;
};

struct Point
{
	int x = 0, y = 0, z = 0;
};

struct Properties
{
	int occupancy = 0;
	float h = 0;
	double kappa = 0;
	double fscore = std::numeric_limits<double>::infinity();
	double gscore = std::numeric_limits<double>::infinity();
	bool closednode = false;
	int parent_i = -1, parent_j = -1;
};

struct World
{
	std::vector<std::vector<Properties>> searchspace;
	World(int height, int width)
	: searchspace(height, std::vector<Properties>(width)) {}
};
}  // namespace

class HuskyAstarNode : public rclcpp::Node
{
public:
	HuskyAstarNode()
	: Node("husky_astar"), plannerworld(Height, Width)
	{
		this->declare_parameter<std::string>("map_topic", "/ugv/map");
		this->declare_parameter<std::string>("pose_topic", "/ugv/pose");
		this->declare_parameter<std::string>("goal_topic", "/ugv/goal");
		this->declare_parameter<std::string>("path_topic", "/ugv/path");
		this->declare_parameter<std::string>("frame_id", "odom");
		// Must match the VoxelMap's resolution (octomap_to_voxelmap kResolution).
		this->declare_parameter<double>("map_resolution", 0.2);
		// The +y shift zed_odom_to_legacy_pose / rviz_goal_to_ugv_goal apply to /ugv/pose and
		// /ugv/goal (one map cell). Removed on input, re-applied on output.
		this->declare_parameter<double>("pose_y_offset_m", 0.2);
		// Husky's defaults (astar.cpp constructor: params = {1.0, 0.0, 0.3, 3}). With b = 0,
		// kappa == 1 everywhere and h is plain Euclidean, i.e. plain A*. Raise b toward 1 to
		// make the search prefer cells away from obstacles.
		this->declare_parameter<double>("kappa_a", 1.0);
		this->declare_parameter<double>("kappa_b", 0.0);
		this->declare_parameter<double>("kappa_c", 0.3);
		this->declare_parameter<double>("wall_dist", 3.0);
		// Keep every Nth cell of the path (Husky used 8 for its visualizer). Start and goal are
		// always kept. fmpc_uncut expects a dense path, hence 1.
		this->declare_parameter<int>("decimation", 1);
		this->declare_parameter<int>("inflation_cells", 2);
		inflation_cells_ = std::max<int64_t>(0, this->get_parameter("inflation_cells").as_int());
		this->declare_parameter<std::string>("path_order", "start_first");

		frame_id_ = this->get_parameter("frame_id").as_string();
		resolution = static_cast<float>(this->get_parameter("map_resolution").as_double());
		pose_y_offset_ = this->get_parameter("pose_y_offset_m").as_double();
		params = {
			this->get_parameter("kappa_a").as_double(),
			this->get_parameter("kappa_b").as_double(),
			this->get_parameter("kappa_c").as_double(),
			static_cast<float>(this->get_parameter("wall_dist").as_double())};
		decimation_ = std::max<int64_t>(1, this->get_parameter("decimation").as_int());
		const std::string order = this->get_parameter("path_order").as_string();
		if (order != "goal_first" && order != "start_first") {
			throw std::invalid_argument("path_order must be 'goal_first' or 'start_first', got '" + order + "'");
		}
		goal_first_ = (order == "goal_first");

		path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
			this->get_parameter("path_topic").as_string(), rclcpp::QoS(10));

		map_sub_ = this->create_subscription<tactical_ugv_autonomous_stack::msg::VoxelMap>(
			this->get_parameter("map_topic").as_string(), rclcpp::QoS(1),
			[this](const tactical_ugv_autonomous_stack::msg::VoxelMap::SharedPtr msg) {mapCallback(*msg);});
		pose_sub_ = this->create_subscription<tactical_ugv_autonomous_stack::msg::LegacyPose>(
			this->get_parameter("pose_topic").as_string(), rclcpp::QoS(10),
			[this](const tactical_ugv_autonomous_stack::msg::LegacyPose::SharedPtr msg) {poseCallback(*msg);});
		goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
			this->get_parameter("goal_topic").as_string(), rclcpp::QoS(10),
			[this](const geometry_msgs::msg::PointStamped::SharedPtr msg) {goalCallback(*msg);});

		RCLCPP_INFO(get_logger(), "Husky A* ready (a=%.2f b=%.2f c=%.2f wall_dist=%.1f, %s path)",
			params.a, params.b, params.c, params.wall_dist, goal_first_ ? "goal-first" : "start-first");
	}

private:
	typedef std::pair<double, std::pair<int, int>> pPair;

	// ---- World <-> grid conversion (see header comment) ----
	int worldToCellX(double x) const {return static_cast<int>(std::floor(x / resolution)) + 1;}
	int worldToCellY(double y_shifted) const
	{
		return static_cast<int>(std::floor((y_shifted - pose_y_offset_) / resolution)) + 1;
	}
	double cellToWorldX(int i) const {return (i - 0.5) * resolution;}
	double cellToWorldY(int j) const {return (j - 0.5) * resolution + pose_y_offset_;}

	// ---- ROS I/O ----
	void poseCallback(const tactical_ugv_autonomous_stack::msg::LegacyPose & msg)
	{
		start.x = worldToCellX(msg.x);
		start.y = worldToCellY(msg.y);
		start_z_ = msg.z;
		pose_received = true;
	}

	void goalCallback(const geometry_msgs::msg::PointStamped & msg)
	{
		goal = Point{worldToCellX(msg.point.x), worldToCellY(msg.point.y), 0};
		goal_received = true;
		RCLCPP_INFO(get_logger(), "New goal (%.2f, %.2f) -> cell (%d, %d)",
			msg.point.x, msg.point.y, goal.x, goal.y);
		// PORT: Husky only planned on map arrival (its goal never changed). Also plan as soon as
		// a new goal arrives so a clicked goal doesn't wait for the next map.
		generatePath();
	}

	void mapCallback(const tactical_ugv_autonomous_stack::msg::VoxelMap & msg)
	{
		const int sx = static_cast<int>(msg.size_x);
		const int sy = static_cast<int>(msg.size_y);
		const int sz = static_cast<int>(msg.size_z);
		if (sx <= 0 || sy <= 0 || sz <= 0 ||
			static_cast<std::size_t>(sx) * sy * sz > msg.data.size())
		{
			RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
				"Ignoring VoxelMap with bad dimensions %dx%dx%d", sx, sy, sz);
			return;
		}
		if (sx != Height || sz != Width) {
			Height = sx;
			Width = sz;
			plannerworld = World(Height, Width);
		}

		// PORT: Husky's updateOccupancyGrid only ever set cells to 1 (its obstacle map was
		// cumulative). /ugv/map is a full snapshot, so rebuild the occupancy grid every time.
		occupancy_.assign(static_cast<std::size_t>(Height) * Width, 0);
		for (int k = 0; k < sz; ++k) {
			for (int j = 0; j < sy; ++j) {
				const std::size_t row = static_cast<std::size_t>(k) * sy * sx + static_cast<std::size_t>(j) * sx;
				for (int i = 0; i < sx; ++i) {
					if (msg.data[row + i] == kOccupied) {
						occupancy_[static_cast<std::size_t>(i) * Width + k] = 1;
					}
				}
			}
		}
		raw_occupancy_ = occupancy_;
		if (inflation_cells_ > 0) {
			const int r = inflation_cells_;
			for (int i = 1; i < Height - 1; ++i) {
				for (int k = 1; k < Width - 1; ++k) {
					if (!raw_occupancy_[static_cast<std::size_t>(i) * Width + k]) {
						continue;
					}
					for (int di = -r; di <= r; ++di) {
						for (int dk = -r; dk <= r; ++dk) {
							const int ii = i + di;
							const int kk = k + dk;
							if (di * di + dk * dk > r * r || ii < 0 || ii >= Height || kk < 0 || kk >= Width) {
								continue;
							}
							occupancy_[static_cast<std::size_t>(ii) * Width + kk] = 1;
						}
					}
				}
			}
		}
		map_received = true;
		generatePath();
	}

	void generatePath()
	{
		if (!(map_received && pose_received && goal_received)) {
			RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
				"Waiting for map/pose/goal (map=%d pose=%d goal=%d)",
				map_received, pose_received, goal_received);
			return;
		}
		if (!isValid(start.x, start.y)) {
			RCLCPP_WARN(get_logger(), "Start cell (%d, %d) is outside the %dx%d grid", start.x, start.y, Height, Width);
			return;
		}
		if (!isValid(goal.x, goal.y)) {
			RCLCPP_WARN(get_logger(), "Goal cell (%d, %d) is outside the %dx%d grid", goal.x, goal.y, Height, Width);
			return;
		}

		resetWorld();
		// PORT: Husky had this check commented out, which let A* "reach" an occupied goal (the
		// destination test runs before the blocked test). Refuse instead, as the legacy LPA* did.
		if (!isUnBlocked(goal.x, goal.y)) {
			RCLCPP_WARN(get_logger(), "Goal cell (%d, %d) is occupied; not planning", goal.x, goal.y);
			return;
		}

		const auto t0 = std::chrono::steady_clock::now();
		generateheuristic();
		astar();
		const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
		RCLCPP_DEBUG(get_logger(), "Plan took %.1f ms", ms);
	}

	// Husky constructor's per-cell initialization, plus the current occupancy.
	void resetWorld()
	{
		for (int i = 0; i < Height; i++) {
			for (int j = 0; j < Width; j++) {
				auto & c = plannerworld.searchspace[i][j];
				const bool near_endpoint =
					(std::abs(i - start.x) <= inflation_cells_ && std::abs(j - start.y) <= inflation_cells_) ||
					(std::abs(i - goal.x) <= inflation_cells_ && std::abs(j - goal.y) <= inflation_cells_);
				c.occupancy = near_endpoint ?
					raw_occupancy_[static_cast<std::size_t>(i) * Width + j] :
					occupancy_[static_cast<std::size_t>(i) * Width + j];
				c.h = 0;
				c.kappa = 0;
				c.fscore = 1000000;
				c.gscore = 1000000;
				c.closednode = false;
				c.parent_i = -1;
				c.parent_j = -1;
			}
		}
	}

	// ---- Below: astar.cpp, unchanged except where marked PORT ----

	float calculate_kappa(float alpha) const
	{
		float exponent;
		float kappa;
		exponent = (float(4.0) * params.a * params.c) - float(std::pow(((params.c * alpha) + (params.a / alpha)), 2));
		if (alpha > 0) {
			kappa = float(1.0) - (params.b * std::exp(exponent));
		} else {
			// PORT: was std::cout + exit(1). alpha >= 1 by construction (get_maxval floors it), so
			// this is unreachable; fall back to the neutral weight rather than kill the node.
			kappa = 1.0f;
		}
		return kappa;
	}

	float eucledian_distance(float xdist, float ydist) const
	{
		return std::sqrt(float(std::pow(xdist, 2) + std::pow(ydist, 2)));
	}

	float get_maxval(float a, float b) const {return a > b ? a : b;}

	void generateheuristic()
	{
		const int wall_seek = 30;
		float alpha = 0.0;

		auto roundedwalldist = float(get_maxval(params.wall_dist, 3));

		float xdist = 0.0;
		float ydist = 0.0;

		for (int i = 0; i < Height; i++) {
			for (int j = 0; j < Width; j++) {
				xdist = float(goal.y) - float(j);
				ydist = float(goal.x) - float(i);

				plannerworld.searchspace[i][j].h = (float(1) - params.b) * eucledian_distance(xdist, ydist);

				plannerworld.searchspace[i][j].fscore = 1000000;
				plannerworld.searchspace[i][j].gscore = 1000000;
				plannerworld.searchspace[i][j].closednode = true;
				plannerworld.searchspace[i][j].parent_i = -1;
				plannerworld.searchspace[i][j].parent_j = -1;

				if (plannerworld.searchspace[i][j].occupancy == 0) {
					plannerworld.searchspace[i][j].closednode = false;

					// PORT: in astar.cpp these eight were declared once at the top of the
					// function and never reset, so a wall found for one cell leaked into every
					// later cell's kappa. Reset per cell.
					float heur1 = 1000000.0, heur2 = 1000000.0;
					float heur1_temp = 1000000.0, heur1_temp1 = 1000000.0;
					float heur1_temp2 = 1000000.0, heur1_temp3 = 1000000.0;
					float heur2_temp = 1000000.0, heur2_temp1 = 1000000.0;
					float heur2_temp2 = 1000000.0, heur2_temp3 = 1000000.0;

					float Hnd[wall_seek];
					std::fill_n(Hnd, wall_seek, 100000);

					int wall_flag1 = 0, wall_flag2 = 0, wall_flag3 = 0, wall_flag4 = 0;
					int wall_flag5 = 0, wall_flag6 = 0, wall_flag7 = 0, wall_flag8 = 0;

					for (int k = 1; k < wall_seek; k++) {
						// SE
						if ((j + k < Width) && (i + k < Height)) {
							if ((plannerworld.searchspace[i + k][j + k].occupancy == 1) && (wall_flag1 != 1)) {
								wall_flag1 = 1;
								heur1_temp = get_maxval(float(std::sqrt(2.0)), std::abs(float(float(k) - roundedwalldist)));
							}
						}
						// NW
						if ((j - k >= 0) && (i - k >= 0)) {
							if ((plannerworld.searchspace[i - k][j - k].occupancy == 1) && (wall_flag2 != 1)) {
								wall_flag2 = 1;
								heur2_temp = get_maxval(float(std::sqrt(2.0)), std::abs(float(float(k) - roundedwalldist)));
							}
						}
						// NE
						if ((j + k < Width) && (i - k >= 0)) {
							if ((plannerworld.searchspace[i - k][j + k].occupancy == 1) && (wall_flag3 != 1)) {
								wall_flag3 = 1;
								heur1_temp1 = get_maxval(float(std::sqrt(2.0)), std::abs(float(float(k) - roundedwalldist)));
							}
						}
						// SW
						if ((j - k >= 0) && (i + k < Height)) {
							if ((plannerworld.searchspace[i + k][j - k].occupancy == 1) && (wall_flag4 != 1)) {
								wall_flag4 = 1;
								heur2_temp1 = get_maxval(float(std::sqrt(2.0)), std::abs(float(float(k) - roundedwalldist)));
							}
						}
						// E
						if (j + k < Width) {
							if ((plannerworld.searchspace[i][j + k].occupancy == 1) && (wall_flag5 != 1)) {
								wall_flag5 = 1;
								heur1_temp2 = get_maxval(float(1), std::abs(float(float(k) - roundedwalldist)));
							}
						}
						// W
						if (j - k >= 0) {
							if ((plannerworld.searchspace[i][j - k].occupancy == 1) && (wall_flag6 != 1)) {
								wall_flag6 = 1;
								heur2_temp2 = get_maxval(float(1), std::abs(float(float(k) - roundedwalldist)));
							}
						}
						// N
						if (i - k >= 0) {
							if ((plannerworld.searchspace[i - k][j].occupancy == 1) && (wall_flag7 != 1)) {
								wall_flag7 = 1;
								heur1_temp3 = get_maxval(float(1), std::abs(float(float(k) - roundedwalldist)));
							}
						}
						// S
						if (i + k < Height) {
							if ((plannerworld.searchspace[i + k][j].occupancy == 1) && (wall_flag8 != 1)) {
								wall_flag8 = 1;
								heur2_temp3 = get_maxval(float(1), std::abs(float(float(k) - roundedwalldist)));
							}
						}

						heur1 = std::min(std::min(std::min(heur1_temp, heur1_temp1), heur1_temp2), heur1_temp3);
						heur2 = std::min(std::min(std::min(heur2_temp, heur2_temp1), heur2_temp2), heur2_temp3);
						Hnd[k] = std::min(heur1, heur2);
					}

					alpha = *std::min_element(Hnd, Hnd + wall_seek);
					plannerworld.searchspace[i][j].kappa = calculate_kappa(alpha);
				}
			}
		}
	}

	bool isValid(int row, int col) const
	{
		return (row >= 0) && (row < Height) && (col >= 0) && (col < Width);
	}

	bool isUnBlocked(int row, int col) const
	{
		return plannerworld.searchspace[row][col].occupancy == 0;
	}

	bool isDestination(int row, int col) const
	{
		return row == goal.x && col == goal.y;
	}

	void tracePath()
	{
		int row = goal.x;
		int col = goal.y;

		// Walk parents from the goal back to the start (only the start is its own parent).
		std::vector<std::pair<int, int>> cells;  // goal -> start
		while (!(plannerworld.searchspace[row][col].parent_i == row &&
			plannerworld.searchspace[row][col].parent_j == col))
		{
			cells.emplace_back(row, col);
			const int temp_row = plannerworld.searchspace[row][col].parent_i;
			const int temp_col = plannerworld.searchspace[row][col].parent_j;
			row = temp_row;
			col = temp_col;
		}
		cells.emplace_back(row, col);  // start

		if (!goal_first_) {
			std::reverse(cells.begin(), cells.end());
		}

		// PORT: Husky published a PointCloud2 of every 8th cell on /waypoints_viewer. Publish a
		// nav_msgs/Path on /ugv/path (decimated by `decimation`, endpoints always kept).
		nav_msgs::msg::Path path;
		path.header.stamp = this->now();
		path.header.frame_id = frame_id_;
		for (std::size_t n = 0; n < cells.size(); ++n) {
			if (n % static_cast<std::size_t>(decimation_) != 0 && n + 1 != cells.size()) {
				continue;
			}
			geometry_msgs::msg::PoseStamped ps;
			ps.header = path.header;
			ps.pose.position.x = cellToWorldX(cells[n].first);
			ps.pose.position.y = cellToWorldY(cells[n].second);
			ps.pose.position.z = start_z_;
			ps.pose.orientation.w = 1.0;
			path.poses.push_back(ps);
		}
		path_pub_->publish(path);
		RCLCPP_INFO(get_logger(), "Published path: %zu cells (%zu poses), start (%d, %d) -> goal (%d, %d)",
			cells.size(), path.poses.size(), start.x, start.y, goal.x, goal.y);
	}

	// One 4-connected successor step, factored out of the four copy-pasted blocks in astar.cpp
	// (identical logic; Husky's West block used ydist=1 instead of xdist=1, same distance).
	// Returns true if the destination was reached (path already published).
	bool expand(int i, int j, int ni, int nj, std::set<pPair> & openList)
	{
		if (!isValid(ni, nj)) {
			return false;
		}
		if (isDestination(ni, nj)) {
			plannerworld.searchspace[ni][nj].parent_i = i;
			plannerworld.searchspace[ni][nj].parent_j = j;
			tracePath();
			return true;
		}
		auto & n = plannerworld.searchspace[ni][nj];
		if (!n.closednode && isUnBlocked(ni, nj)) {
			const float gNew = plannerworld.searchspace[i][j].gscore + n.kappa * eucledian_distance(1.0f, 0.0f);
			const float fNew = gNew + n.h;
			if (n.fscore == FLT_MAX || n.fscore > fNew) {
				openList.insert(std::make_pair(fNew, std::make_pair(ni, nj)));
				n.fscore = fNew;
				n.gscore = gNew;
				n.parent_i = i;
				n.parent_j = j;
			}
		}
		return false;
	}

	void astar()
	{
		if (isDestination(start.x, start.y)) {
			RCLCPP_INFO(get_logger(), "Already at the destination");
			return;
		}

		int i = start.x;
		int j = start.y;

		plannerworld.searchspace[i][j].closednode = false;
		plannerworld.searchspace[i][j].fscore = 0;
		plannerworld.searchspace[i][j].gscore = 0;
		plannerworld.searchspace[i][j].parent_i = i;
		plannerworld.searchspace[i][j].parent_j = j;

		std::set<pPair> openList;
		openList.insert(std::make_pair(0.0, std::make_pair(i, j)));

		while (!openList.empty()) {
			pPair p = *openList.begin();
			openList.erase(openList.begin());
			i = p.second.first;
			j = p.second.second;
			plannerworld.searchspace[i][j].closednode = true;

			if (expand(i, j, i - 1, j, openList) ||  // North
				expand(i, j, i + 1, j, openList) ||  // South
				expand(i, j, i, j + 1, openList) ||  // East
				expand(i, j, i, j - 1, openList))    // West
			{
				return;
			}
		}

		RCLCPP_WARN(get_logger(), "Failed to find a path from (%d, %d) to (%d, %d)",
			start.x, start.y, goal.x, goal.y);
	}

	int Height = 100;
	int Width = 100;
	float resolution = 0.2f;
	double pose_y_offset_ = 0.2;
	double start_z_ = 0.0;
	Params params{1.0, 0.0, 0.3, 3};
	Point start, goal;
	bool map_received = false, pose_received = false, goal_received = false;
	World plannerworld;
	std::vector<uint8_t> occupancy_;
	std::vector<uint8_t> raw_occupancy_;
	int inflation_cells_ = 2;
	int64_t decimation_ = 1;
	bool goal_first_ = true;
	std::string frame_id_;

	rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
	rclcpp::Subscription<tactical_ugv_autonomous_stack::msg::VoxelMap>::SharedPtr map_sub_;
	rclcpp::Subscription<tactical_ugv_autonomous_stack::msg::LegacyPose>::SharedPtr pose_sub_;
	rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
};

int main(int argc, char ** argv)
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<HuskyAstarNode>());
	rclcpp::shutdown();
	return 0;
}
