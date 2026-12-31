// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2025 projectchrono.org
// All right reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Demo of an ARTcar carrying a forward-looking depth camera, with Chrono::ROS
// publishing:
//
//   /pointcloud                    sensor_msgs/PointCloud2 (depth image converted to XYZ points)
//   /input/driver_inputs           chrono_ros_interfaces/DriverInputs (SUBSCRIBED: steering, throttle, braking)
//   /odom/pose                     geometry_msgs/PoseStamped
//   /odom/twist                    geometry_msgs/TwistStamped
//   /odom/accel                    geometry_msgs/AccelStamped
//   /clock, /tf                    simulation clock and transforms (world -> chassis -> depth camera)
//
// The run-time visualization also shows the planner's goal (/ugv/goal, red marker) and path (/ugv/path, green line),
// when something publishes them, and the local target the trajectory planner's MPC is currently driving to (blue
// marker), read from the planner's diagnostic log in $UGV_LOG_DIR. These are drawn in the window only: the depth camera
// does not see them.
//
// Command line options:
//   --snow[=true|false]            drive on deformable snow (SCM terrain) instead of rigid ground (default: false)
//   --record[=file]                save the run for later replay (default file: sim_recording.bin, in $UGV_LOG_DIR if
//                                  set). Setting the environment variable CHRONO_RECORD=1 does the same. A recorded
//                                  run also writes, next to the recording, sim_dynamics.csv (commands, vehicle motion
//                                  and wheels, every 20 ms) and sim_run_info.json (the settings of the run).
//   --replay=file                  replay a recorded run: no physics, sensors or ROS. The mouse moves the camera
//                                  (left drag: orbit, middle drag: pan, wheel or right drag: zoom); F follows the car,
//                                  Space pauses, R restarts, Left/Right jump 2 s, Up/Down change the speed.
//
// Example (from a sourced ROS 2 shell):
//   ros2 topic pub -r 10 /input/driver_inputs chrono_ros_interfaces/msg/DriverInputs \
//        "{steering: 0.3, throttle: 0.4, braking: 0.0}"
//   ros2 topic echo /odom/twist
//   rviz2   (fixed frame: world, add PointCloud2 on /pointcloud)
//
// =============================================================================

#include "chrono/core/ChTypes.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChRealtimeStep.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

#include "chrono_ros/ChROSManager.h"
#include "chrono_ros/ChROSHandler.h"
#include "chrono_ros/handlers/ChROSClockHandler.h"
#include "chrono_ros/handlers/ChROSBodyHandler.h"
#include "chrono_ros/handlers/ChROSTFHandler.h"
#include "chrono_ros/handlers/ChROSHandlerUtilities.h"
#include "chrono_ros/handlers/sensor/ChROSLidarHandler_ipc.h"
#include "chrono_ros/handlers/vehicle/ChROSDriverInputsHandler.h"

#include "chrono_vehicle/ChDriver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/terrain/SCMTerrain.h"
#include "chrono_models/vehicle/artcar/ARTcar.h"

#include "chrono_sensor/ChSensorManager.h"
#include "chrono_sensor/sensors/ChDepthCamera.h"
#include "chrono_sensor/filters/ChFilterVisualize.h"

#ifdef CHRONO_VSG
    #include "chrono_vehicle/wheeled_vehicle/ChWheeledVehicleVisualSystemVSG.h"
using namespace chrono::vsg3d;
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace chrono;
using namespace chrono::ros;
using namespace chrono::vehicle;
using namespace chrono::vehicle::artcar;
using namespace chrono::sensor;

// =============================================================================
// A smooth, round hill (raised cosine) that the car can drive over, on rigid ground only. It is well inside the
// planner's map and clear of the box obstacles. The depth point cloud treats its surface as ground (see below), so the
// planner does not see it as an obstacle.
// =============================================================================

const double hill_x = 10.0;      // center [m]
const double hill_y = 2.0;       // center [m]
const double hill_radius = 1.5;  // [m]
const double hill_height = 0.2;  // [m], steepest slope = pi * height / (2 * radius), about 12 degrees
bool use_hill = true;            // switched off on snow

// Height of the ground surface at (x, y)
double GroundHeight(double x, double y) {
    const double r = std::hypot(x - hill_x, y - hill_y);
    if (!use_hill || r >= hill_radius)
        return 0;
    return 0.5 * hill_height * (1 + std::cos(CH_PI * r / hill_radius));
}

// Triangle mesh of the hill (world coordinates), as rings of vertices around the summit
std::shared_ptr<ChTriangleMeshConnected> MakeHillMesh() {
    const int rings = 24;
    const int sectors = 72;
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    auto& vertices = mesh->GetCoordsVertices();
    auto& faces = mesh->GetIndicesVertexes();

    vertices.push_back(ChVector3d(hill_x, hill_y, hill_height));
    for (int i = 1; i <= rings; i++) {
        const double r = hill_radius * i / rings;
        const double z = 0.5 * hill_height * (1 + std::cos(CH_PI * r / hill_radius));
        for (int j = 0; j < sectors; j++) {
            const double a = CH_2PI * j / sectors;
            vertices.push_back(ChVector3d(hill_x + r * std::cos(a), hill_y + r * std::sin(a), z));
        }
    }

    // Counter-clockwise seen from above, so that the normals point up
    auto index = [](int ring, int j) { return 1 + (ring - 1) * sectors + j % sectors; };
    for (int j = 0; j < sectors; j++)
        faces.push_back(ChVector3i(0, index(1, j), index(1, j + 1)));
    for (int i = 1; i < rings; i++) {
        for (int j = 0; j < sectors; j++) {
            faces.push_back(ChVector3i(index(i, j), index(i + 1, j), index(i + 1, j + 1)));
            faces.push_back(ChVector3i(index(i, j), index(i + 1, j + 1), index(i, j + 1)));
        }
    }
    return mesh;
}

// =============================================================================
// Depth image -> point cloud handler.
//
// The depth image is unprojected to 3D points (in the camera frame) in the main process and sent to the ROS node using
// the existing point cloud IPC message (the same one used for Chrono lidars), so the ROS side is unchanged and the data
// is published as sensor_msgs/PointCloud2 with fields x, y, z, intensity.
//
// Chrono's depth camera stores, for each pixel, the distance along the viewing ray (a range, not a z-depth), and
// generates the ray for pixel (col, row) as (see depth_cam_raygen.cu, pinhole lens):
//     dir = normalize(forward - u * h * left + v * h * up)
//     u = (col + 0.5) / W * 2 - 1,  v = ((row + 0.5) / H * 2 - 1) * H / W,  h = 2 * hFOV / pi
// The same expression is used here so that points are consistent with what was traced.
//
// Points near the ground (the plane z = 0 in the world frame) are dropped here, using the camera pose at the time the
// frame was captured. The ROS side transforms the cloud with the pose at the time it arrives, so while the car pitches,
// ground points left in the cloud would be lifted above the mapping's height cutoff and show up as obstacles.
// =============================================================================

class ChROSDepthPointCloudHandler : public ChROSHandler {
  public:
    ChROSDepthPointCloudHandler(double update_rate,
                                std::shared_ptr<ChDepthCamera> camera,
                                const std::string& topic_name)
        : ChROSHandler(update_rate), m_camera(camera), m_topic_name(topic_name), m_last_publish_time(-1) {}

    virtual bool Initialize(std::shared_ptr<ChROSInterface> interface) override {
        return ChROSHandlerUtilities::CheckROSTopicName(interface, m_topic_name);
    }

    // The ROS node uses this type to select the PointCloud2 publisher
    virtual ipc::MessageType GetMessageType() const override { return ipc::MessageType::LIDAR_POINTCLOUD; }

    virtual std::vector<uint8_t> GetSerializedData(double time) override {
        // Remember where the camera was; this is called much more often than frames are captured
        m_poses.push_back({time, m_camera->GetParent()->GetVisualModelFrame() * m_camera->GetOffsetPose()});
        while (m_poses.front().first < time - 1.0)
            m_poses.pop_front();

        // Throttle to the handler rate
        double period = GetUpdateRate() > 0 ? 1.0 / GetUpdateRate() : 0.0;
        if (m_last_publish_time >= 0 && (time - m_last_publish_time) < period)
            return {};

        auto depth = m_camera->GetMostRecentBuffer<UserDepthBufferPtr>();
        if (!depth || !depth->Buffer)
            return {};

        // Only publish new frames
        if (depth->TimeStamp == m_last_stamp)
            return {};

        const uint32_t width = depth->Width;
        const uint32_t height = depth->Height;
        if (width != m_width || height != m_height)
            BuildRayTable(width, height);

        const float max_depth = m_camera->GetMaxDepth();
        const PixelDepth* pixels = depth->Buffer.get();

        // Header + (up to) width*height points of 4 floats (x, y, z, intensity)
        m_buffer.resize(sizeof(ipc::LidarPointCloudData) + size_t(width) * height * 4 * sizeof(float));
        float* out = reinterpret_cast<float*>(m_buffer.data() + sizeof(ipc::LidarPointCloudData));

        // Camera pose when this frame was captured
        const auto& pose = *std::min_element(m_poses.begin(), m_poses.end(), [&](const auto& a, const auto& b) {
            return std::abs(a.first - depth->TimeStamp) < std::abs(b.first - depth->TimeStamp);
        });

        // Drop rays that hit nothing (range clamped to max depth), invalid values, and the ground
        uint32_t num_points = 0;
        for (size_t i = 0; i < size_t(width) * height; i++) {
            float d = pixels[i].depth;
            if (!std::isfinite(d) || d <= 0.0f || d >= max_depth)
                continue;
            ChVector3d point(d * m_rays[3 * i + 0], d * m_rays[3 * i + 1], d * m_rays[3 * i + 2]);
            const ChVector3d in_world = pose.second.TransformPointLocalToParent(point);
            if (in_world.z() < GroundHeight(in_world.x(), in_world.y()) + ground_cutoff)
                continue;
            out[0] = d * m_rays[3 * i + 0];  // x: forward
            out[1] = d * m_rays[3 * i + 1];  // y: left
            out[2] = d * m_rays[3 * i + 2];  // z: up
            out[3] = d;                      // "intensity" channel carries the range
            out += 4;
            num_points++;
        }

        // The node expects exactly width * height * 16 bytes of payload: send an unorganized cloud (height = 1)
        m_buffer.resize(sizeof(ipc::LidarPointCloudData) + size_t(num_points) * 4 * sizeof(float));
        ipc::LidarPointCloudData header;
        std::memset(&header, 0, sizeof(header));
        std::strncpy(header.topic_name, m_topic_name.c_str(), sizeof(header.topic_name) - 1);
        std::strncpy(header.frame_id, m_camera->GetName().c_str(), sizeof(header.frame_id) - 1);
        header.width = num_points;
        header.height = 1;
        std::memcpy(m_buffer.data(), &header, sizeof(header));

        m_last_publish_time = time;
        m_last_stamp = depth->TimeStamp;
        return m_buffer;
    }

  private:
    // Precompute unit ray directions (camera frame) for every pixel; only depends on resolution and FOV
    void BuildRayTable(uint32_t width, uint32_t height) {
        const float h = 2.0f * m_camera->GetHFOV() / float(CH_PI);
        m_rays.resize(size_t(width) * height * 3);
        for (uint32_t row = 0; row < height; row++) {
            for (uint32_t col = 0; col < width; col++) {
                float u = (col + 0.5f) / width * 2.0f - 1.0f;
                float v = ((row + 0.5f) / height * 2.0f - 1.0f) * float(height) / float(width);
                float x = 1.0f;
                float y = -u * h;
                float z = v * h;
                float inv = 1.0f / std::sqrt(x * x + y * y + z * z);
                size_t i = size_t(row) * width + col;
                m_rays[3 * i + 0] = x * inv;
                m_rays[3 * i + 1] = y * inv;
                m_rays[3 * i + 2] = z * inv;
            }
        }
        m_width = width;
        m_height = height;
    }

    std::shared_ptr<ChDepthCamera> m_camera;
    std::string m_topic_name;
    double m_last_publish_time;
    float m_last_stamp = -1;
    uint32_t m_width = 0;
    uint32_t m_height = 0;
    std::vector<float> m_rays;
    std::deque<std::pair<double, ChFrame<>>> m_poses;  // recent (time, camera frame in world)

    static constexpr double ground_cutoff = 0.05;  // [m]
    std::vector<uint8_t> m_buffer;
};

// Planner markers, in the world frame. A "new" flag says the corresponding value has changed.
struct PlanMarkers {
    ChVector3d goal;
    ChVector3d target;
    std::vector<ChVector3d> path;
    bool new_goal = false;
    bool new_path = false;
    bool new_target = false;
};

// Latest commands sent by the stack; NaN until the first message
struct Commands {
    double drive_speed = NAN;  // /drive
    double drive_steer = NAN;
    double mpc_vx = NAN;  // first step of /ugv/control_sequence
    double mpc_delta = NAN;
    std::chrono::steady_clock::time_point drive_time;  // arrival times
    std::chrono::steady_clock::time_point mpc_time;
};

// =============================================================================
// Recording of a run, for replay.
//
// File layout: magic, snow flag, number of bodies, then one frame per rendered frame: time, position and rotation of all
// bodies (in the order of ChSystem::GetBodies), snow grid nodes that changed, and markers that changed. A replay builds
// the same scene and applies the frames, so a recording only matches the version of this demo that made it.
// =============================================================================

const char recording_magic[8] = {'A', 'R', 'T', 'R', 'E', 'C', '0', '1'};

struct Frame {
    double time = 0;
    std::vector<float> poses;  // x, y, z, e0, e1, e2, e3 for every body
    std::vector<SCMTerrain::NodeLevel> nodes;
    PlanMarkers markers;
};

template <typename T>
void Write(std::ostream& out, const T& value) {
    out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}

template <typename T>
bool Read(std::istream& in, T& value) {
    return static_cast<bool>(in.read(reinterpret_cast<char*>(&value), sizeof(T)));
}

void WritePoint(std::ostream& out, const ChVector3d& p) {
    Write(out, static_cast<float>(p.x()));
    Write(out, static_cast<float>(p.y()));
}

bool ReadPoint(std::istream& in, ChVector3d& p) {
    float x = 0, y = 0;
    if (!Read(in, x) || !Read(in, y))
        return false;
    p = ChVector3d(x, y, 0);
    return true;
}

class Recorder {
  public:
    Recorder(const std::string& filename, bool snow, ChSystem& sys) : m_sys(sys), m_out(filename, std::ios::binary) {
        if (!m_out) {
            std::cerr << "Cannot write " << filename << ": this run is not recorded" << std::endl;
            return;
        }
        m_out.write(recording_magic, sizeof(recording_magic));
        Write(m_out, static_cast<uint8_t>(snow));
        Write(m_out, static_cast<uint32_t>(sys.GetBodies().size()));
        std::cout << "Recording to " << filename << std::endl;
    }

    // Call after every simulation step: the snow only reports the nodes changed in the last one
    void AddNodes(const std::vector<SCMTerrain::NodeLevel>& nodes) {
        for (const auto& n : nodes)
            m_nodes[{n.first.x(), n.first.y()}] = n.second;
    }

    void AddFrame(double time, const PlanMarkers& markers) {
        if (!m_out)
            return;
        Write(m_out, time);
        for (const auto& body : m_sys.GetBodies()) {
            const auto& p = body->GetPos();
            const auto& q = body->GetRot();
            for (double v : {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3()})
                Write(m_out, static_cast<float>(v));
        }

        Write(m_out, static_cast<uint32_t>(m_nodes.size()));
        for (const auto& n : m_nodes) {
            Write(m_out, static_cast<int32_t>(n.first.first));
            Write(m_out, static_cast<int32_t>(n.first.second));
            Write(m_out, static_cast<float>(n.second));
        }
        m_nodes.clear();

        Write(m_out, static_cast<uint8_t>(markers.new_goal | (markers.new_target << 1) | (markers.new_path << 2)));
        if (markers.new_goal)
            WritePoint(m_out, markers.goal);
        if (markers.new_target)
            WritePoint(m_out, markers.target);
        if (markers.new_path) {
            Write(m_out, static_cast<uint32_t>(markers.path.size()));
            for (const auto& p : markers.path)
                WritePoint(m_out, p);
        }

        m_out.flush();  // the demo is usually stopped with Ctrl-C
    }

  private:
    ChSystem& m_sys;
    std::ofstream m_out;
    std::map<std::pair<int, int>, double> m_nodes;
};

// Read the next frame; returns false at the end of the file (an incomplete last frame is ignored)
bool ReadFrame(std::istream& in, size_t num_bodies, Frame& frame) {
    if (!Read(in, frame.time))
        return false;
    frame.poses.resize(7 * num_bodies);
    if (!in.read(reinterpret_cast<char*>(frame.poses.data()), frame.poses.size() * sizeof(float)))
        return false;

    uint32_t count = 0;
    if (!Read(in, count))
        return false;
    frame.nodes.clear();
    for (uint32_t i = 0; i < count; i++) {
        int32_t x = 0, y = 0;
        float level = 0;
        if (!Read(in, x) || !Read(in, y) || !Read(in, level))
            return false;
        frame.nodes.push_back({ChVector2i(x, y), level});
    }

    uint8_t flags = 0;
    if (!Read(in, flags))
        return false;
    PlanMarkers& m = frame.markers;
    m = PlanMarkers();
    m.new_goal = flags & 1;
    m.new_target = flags & 2;
    m.new_path = flags & 4;
    if (m.new_goal && !ReadPoint(in, m.goal))
        return false;
    if (m.new_target && !ReadPoint(in, m.target))
        return false;
    if (m.new_path) {
        if (!Read(in, count) || count > 100000)
            return false;
        m.path.resize(count);
        for (auto& p : m.path) {
            if (!ReadPoint(in, p))
                return false;
        }
    }
    return true;
}

// =============================================================================
// Log of the vehicle dynamics and the commands (CSV, one row per sample) and of the run settings (JSON).
// Wheels and front steering are named fl, fr, rl, rr. Fields with no value are left empty.
//
// Frames: x, y, z, roll, pitch, yaw are the chassis in the world (same point as /odom/pose); vx, vy, ax, ay are in the
// chassis frame (x forward, y left). Slip angle and ratio are computed from the wheel center velocity:
// slip_angle = atan2(v_lateral, |v_forward|), slip_ratio = (omega R - v_forward) / max(|v_forward|, |omega R|).
// =============================================================================

class DynamicsLog {
  public:
    DynamicsLog(const std::string& filename, ARTcar& car, ChTerrain* terrain, SCMTerrain* snow)
        : m_car(car), m_terrain(terrain), m_snow(snow), m_out(filename) {
        if (!m_out) {
            std::cerr << "Cannot write " << filename << ": the dynamics are not logged" << std::endl;
            return;
        }
        m_out << "sim_time_s,wall_time_s,cmd_speed_mps,cmd_steer_rad,cmd_age_s,mpc_vx_mps,mpc_delta_f_rad,mpc_age_s,"
                 "steering_requested,steering_applied,throttle,braking,x_m,y_m,z_m,roll_rad,pitch_rad,yaw_rad,"
                 "vx_mps,vy_mps,yaw_rate_radps,ax_mps2,ay_mps2,sideslip_rad,steer_angle_fl_rad,steer_angle_fr_rad,"
                 "motor_torque_Nm";
        for (const char* wheel : {"fl", "fr", "rl", "rr"}) {
            for (const char* name : {"spin_radps", "slip_ratio", "slip_angle_rad", "force_x_N", "force_y_N",
                                     "force_z_N", "sinkage_m"})
                m_out << "," << wheel << "_" << name;
        }
        m_out << "\n";
        std::cout << "Logging the dynamics to " << filename << std::endl;
    }

    void Add(double time, double steering_requested, const DriverInputs& inputs, const Commands& commands) {
        if (!m_out)
            return;
        auto chassis = m_car.GetChassisBody();
        auto& vehicle = m_car.GetVehicle();

        const auto pos = chassis->GetPos();
        const auto q = chassis->GetRot();
        const ChVector3d x_axis = q.GetAxisX();
        const ChVector3d y_axis = q.GetAxisY();
        const ChVector3d z_axis = q.GetAxisZ();
        const ChVector3d velocity = chassis->GetPosDt();
        const ChVector3d v_local = chassis->GetRot().RotateBack(velocity);

        // Acceleration as the velocity change over the sample (the instantaneous value is very noisy)
        ChVector3d a_local(NAN, NAN, NAN);
        if (time > m_last_time)
            a_local = chassis->GetRot().RotateBack((velocity - m_last_velocity) / (time - m_last_time));
        m_last_velocity = velocity;
        m_last_time = time;

        const auto now = std::chrono::steady_clock::now();
        const double wall = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();

        m_out << std::fixed << std::setprecision(4) << time << "," << wall << std::defaultfloat << std::setprecision(6);
        Field(commands.drive_speed);
        Field(commands.drive_steer);
        Field(std::isnan(commands.drive_speed) ? NAN
                                               : std::chrono::duration<double>(now - commands.drive_time).count());
        Field(commands.mpc_vx);
        Field(commands.mpc_delta);
        Field(std::isnan(commands.mpc_vx) ? NAN : std::chrono::duration<double>(now - commands.mpc_time).count());
        Field(steering_requested);
        Field(inputs.m_steering);
        Field(inputs.m_throttle);
        Field(inputs.m_braking);
        Field(pos.x());
        Field(pos.y());
        Field(pos.z());
        Field(std::atan2(y_axis.z(), z_axis.z()));                       // roll
        Field(std::asin(ChClamp(-x_axis.z(), -1.0, 1.0)));              // pitch
        Field(std::atan2(x_axis.y(), x_axis.x()));                       // yaw
        Field(v_local.x());
        Field(v_local.y());
        Field(chassis->GetAngVelLocal().z());
        Field(a_local.x());
        Field(a_local.y());
        Field(v_local.Length() > min_speed ? std::atan2(v_local.y(), std::abs(v_local.x())) : NAN);

        // Steering angle of the front wheels, from the direction of their axles in the chassis frame
        for (auto side : {VehicleSide::LEFT, VehicleSide::RIGHT}) {
            ChVector3d axle = q.RotateBack(vehicle.GetWheel(0, side)->GetSpindle()->GetRot().GetAxisY());
            Field(std::atan2(-axle.x(), axle.y()));
        }
        Field(vehicle.GetPowertrainAssembly()->GetEngine()->GetOutputMotorshaftTorque());

        for (int axle = 0; axle < 2; axle++) {
            for (auto side : {VehicleSide::LEFT, VehicleSide::RIGHT}) {
                auto wheel = vehicle.GetWheel(axle, side);
                auto spindle = wheel->GetSpindle();

                ChVector3d forward = Vcross(spindle->GetRot().GetAxisY(), ChVector3d(0, 0, 1)).GetNormalized();
                ChVector3d left = Vcross(ChVector3d(0, 0, 1), forward);
                const double v_forward = Vdot(spindle->GetPosDt(), forward);
                const double v_lateral = Vdot(spindle->GetPosDt(), left);
                const double omega = Vdot(spindle->GetAngVelParent(), left);  // positive when rolling forward
                const double v_rolling = omega * wheel->GetTire()->GetRadius();
                const double v_slip = std::max(std::abs(v_forward), std::abs(v_rolling));

                Field(omega);
                Field(v_slip > min_speed ? (v_rolling - v_forward) / v_slip : NAN);
                Field(std::hypot(v_forward, v_lateral) > min_speed ? std::atan2(v_lateral, std::abs(v_forward)) : NAN);

                const ChVector3d force = wheel->GetTire()->ReportTireForce(m_terrain).force;
                Field(force.x());
                Field(force.y());
                Field(force.z());
                Field(m_snow ? m_snow->GetNodeInfo(spindle->GetPos()).sinkage : NAN);
            }
        }
        m_out << "\n";
        m_out.flush();  // the demo is usually stopped with Ctrl-C
    }

  private:
    void Field(double value) {
        m_out << ",";
        if (std::isfinite(value))
            m_out << value;
    }

    static constexpr double min_speed = 0.05;  // slip is not defined at standstill [m/s]

    ARTcar& m_car;
    ChTerrain* m_terrain;
    SCMTerrain* m_snow;
    std::ofstream m_out;
    ChVector3d m_last_velocity;
    double m_last_time = 1e30;
};

// =============================================================================
// Planner goal and path, drawn in the VSG window.
//
// The topics are read by a small rclpy child process (this process does not link ROS), which prints one line per
// message. The MPC's local target is not published, so the same process follows the MPC's diagnostic log and picks the
// goal of each accepted solve of the first segment. The markers are added to the visualization system only, not to the Chrono system, so that sensors never see
// them. POSIX only.
// =============================================================================

#if defined(CHRONO_VSG) && !defined(_WIN32)

// Shift of the planner frame relative to "world" (the stack's default grid_origin_offset_x_m, and its
// grid_origin_offset_y_m plus one 0.2 m map cell)
const double plan_offset_x = 1.1;
const double plan_offset_y = 0.3;

// Must not contain single quotes
const char* plan_relay_script = R"(
import os, re, rclpy
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Path

rclpy.init()
node = rclpy.create_node("chrono_plan_overlay")
parent = os.getppid()

def emit(tag, points):
    print(tag, " ".join("%.3f %.3f" % (p.x, p.y) for p in points), flush=True)

node.create_subscription(PointStamped, "/ugv/goal", lambda m: emit("G", [m.point]), 10)
node.create_subscription(Path, "/ugv/path", lambda m: emit("P", [q.pose.position for q in m.poses]), 10)

# Commands, for the dynamics log
try:
    from ackermann_msgs.msg import AckermannDriveStamped
    node.create_subscription(AckermannDriveStamped, "/drive",
                             lambda m: print("D", m.drive.speed, m.drive.steering_angle, flush=True), 10)
except ImportError:
    pass
try:
    from tactical_ugv_autonomous_stack.msg import ControlSequence
    node.create_subscription(ControlSequence, "/ugv/control_sequence",
                             lambda m: len(m.data) >= 2 and print("C", m.data[0], m.data[1], flush=True), 10)
except ImportError:
    pass
log_dir = os.environ.get("UGV_LOG_DIR")
log_path = os.path.join(log_dir, "Dgnstc_TRAJECTORY_PLANNER_DIAG_Log.txt") if log_dir else None
pattern = re.compile(r"ATTEMPT plan=\d+ seg=0 .*? accepted=1 .*? goal=([-\d.]+),([-\d.]+) ")
log = None
pending = ""

# Report the newest local target among the lines added to the log since the last call
def follow_log():
    global log, pending
    if log is None:
        if not (log_path and os.path.exists(log_path)):
            return
        log = open(log_path, errors="replace")
    pending += log.read()
    lines = pending.split("\n")
    pending = lines.pop()
    for line in reversed(lines):
        found = pattern.search(line)
        if found:
            print("L", found.group(1), found.group(2), flush=True)
            return

try:
    while rclpy.ok() and os.getppid() == parent:
        rclpy.spin_once(node, timeout_sec=0.1)
        follow_log()
except (KeyboardInterrupt, BrokenPipeError):
    pass
)";

class PlanOverlay {
  public:
    // Create the (initially hidden) markers. Must be called before the visualization system is initialized.
    // Without listening, the markers are only set through Set() (used for replay).
    PlanOverlay(ChVisualSystemVSG& vis, bool listen) : m_vis(vis), m_data(std::make_shared<Data>()) {
        auto segment = chrono_types::make_shared<ChVisualShapeBox>(segment_length, 0.025, 0.005);
        segment->SetColor(ChColor(0.0f, 0.8f, 0.1f));
        for (int i = 0; i < max_segments; i++)
            m_segments.push_back(m_vis.AddVisualModel(segment, Hidden()));

        auto pole = chrono_types::make_shared<ChVisualShapeCylinder>(0.012, 0.4);
        pole->SetColor(ChColor(0.9f, 0.05f, 0.05f));
        auto ball = chrono_types::make_shared<ChVisualShapeSphere>(0.06);
        ball->SetColor(ChColor(0.9f, 0.05f, 0.05f));
        m_pole = m_vis.AddVisualModel(pole, Hidden());
        m_ball = m_vis.AddVisualModel(ball, Hidden());

        auto target_pole = chrono_types::make_shared<ChVisualShapeCylinder>(0.008, 0.2);
        target_pole->SetColor(ChColor(0.05f, 0.25f, 0.95f));
        auto target_ball = chrono_types::make_shared<ChVisualShapeSphere>(0.04);
        target_ball->SetColor(ChColor(0.05f, 0.25f, 0.95f));
        m_target_pole = m_vis.AddVisualModel(target_pole, Hidden());
        m_target_ball = m_vis.AddVisualModel(target_ball, Hidden());

        if (!listen)
            return;

        std::string command = std::string("exec python3 -c '") + plan_relay_script + "'";
        FILE* pipe = popen(command.c_str(), "r");
        if (!pipe) {
            std::cerr << "Cannot start the goal/path listener: they will not be shown" << std::endl;
            return;
        }

        // The thread only touches the shared data, so it can safely outlive this object
        std::thread([pipe, data = m_data]() {
            char* line = nullptr;
            size_t size = 0;
            while (getline(&line, &size, pipe) > 0) {
                std::istringstream in(line);
                char tag = 0;
                in >> tag;
                if (tag == 'D' || tag == 'C') {
                    double a, b;
                    if (in >> a >> b) {
                        std::lock_guard<std::mutex> lock(data->mutex);
                        Commands& c = data->commands;
                        (tag == 'D' ? c.drive_speed : c.mpc_vx) = a;
                        (tag == 'D' ? c.drive_steer : c.mpc_delta) = b;
                        (tag == 'D' ? c.drive_time : c.mpc_time) = std::chrono::steady_clock::now();
                    }
                    continue;
                }
                std::vector<ChVector3d> points;
                double x, y;
                while (in >> x >> y)
                    points.push_back({x - plan_offset_x, y - plan_offset_y, 0});
                std::lock_guard<std::mutex> lock(data->mutex);
                if (tag == 'G' && !points.empty()) {
                    data->goal = points[0];
                    data->new_goal = true;
                } else if (tag == 'L' && !points.empty()) {
                    data->target = points[0];
                    data->new_target = true;
                } else if (tag == 'P') {
                    data->path = points;
                    data->new_path = true;
                }
            }
            free(line);
            pclose(pipe);
        }).detach();
    }

    Commands GetCommands() {
        std::lock_guard<std::mutex> lock(m_data->mutex);
        return m_data->commands;
    }

    // Set the markers directly
    void Set(const PlanMarkers& markers) {
        std::lock_guard<std::mutex> lock(m_data->mutex);
        static_cast<PlanMarkers&>(*m_data) = markers;
    }

    // Hide all markers
    void Clear() {
        std::lock_guard<std::mutex> lock(m_data->mutex);
        for (int id : {m_pole, m_ball, m_target_pole, m_target_ball})
            m_vis.UpdateVisualModel(id, Hidden());
        for (int id : m_segments)
            m_vis.UpdateVisualModel(id, Hidden());
        static_cast<PlanMarkers&>(*m_data) = PlanMarkers();
    }

    // Move the markers to the most recently received goal and path, and return what changed
    PlanMarkers Update() {
        std::lock_guard<std::mutex> lock(m_data->mutex);
        PlanMarkers changed = *m_data;
        if (m_data->new_goal) {
            m_vis.UpdateVisualModel(m_pole, ChFrame<>(m_data->goal + ChVector3d(0, 0, 0.2), QUNIT));
            m_vis.UpdateVisualModel(m_ball, ChFrame<>(m_data->goal + ChVector3d(0, 0, 0.42), QUNIT));
            m_data->new_goal = false;
        }
        if (m_data->new_target) {
            m_vis.UpdateVisualModel(m_target_pole, ChFrame<>(m_data->target + ChVector3d(0, 0, 0.1), QUNIT));
            m_vis.UpdateVisualModel(m_target_ball, ChFrame<>(m_data->target + ChVector3d(0, 0, 0.22), QUNIT));
            m_data->new_target = false;
        }
        if (m_data->new_path) {
            int used = 0;
            for (size_t i = 1; i < m_data->path.size(); i++) {
                ChVector3d start = m_data->path[i - 1];
                ChVector3d delta = m_data->path[i] - start;
                double length = delta.Length();
                if (length < 1e-6)
                    continue;
                // Cover this leg of the path with fixed-length segments
                int count = static_cast<int>(std::ceil(length / segment_length));
                auto rot = QuatFromAngleZ(std::atan2(delta.y(), delta.x()));
                for (int k = 0; k < count && used < max_segments; k++) {
                    ChVector3d center = start + delta * ((k + 0.5) / count) + ChVector3d(0, 0, 0.03);
                    m_vis.UpdateVisualModel(m_segments[used++], ChFrame<>(center, rot));
                }
            }
            while (used < max_segments)
                m_vis.UpdateVisualModel(m_segments[used++], Hidden());
            m_data->new_path = false;
        }
        return changed;
    }

  private:
    struct Data : PlanMarkers {
        Commands commands;
        std::mutex mutex;
    };

    // Markers not in use are parked far below the ground
    static ChFrame<> Hidden() { return ChFrame<>(ChVector3d(0, 0, -1000), QUNIT); }

    static constexpr double segment_length = 0.1;
    static constexpr int max_segments = 400;

    ChVisualSystemVSG& m_vis;
    std::shared_ptr<Data> m_data;
    std::vector<int> m_segments;
    int m_pole;
    int m_ball;
    int m_target_pole;
    int m_target_ball;
};

// =============================================================================
// Replay of a recorded run
// =============================================================================

class ReplayControls : public ChEventHandlerVSG {
  public:
    virtual void process(vsg::KeyPressEvent& key) override {
        switch (key.keyBase) {
            case vsg::KEY_Space:
                paused = !paused;
                break;
            case vsg::KEY_r:
                seek = -1e9;
                break;
            case vsg::KEY_f:
                follow = !follow;
                break;
            case vsg::KEY_Left:
                seek -= 2;
                break;
            case vsg::KEY_Right:
                seek += 2;
                break;
            case vsg::KEY_Up:
                speed = std::min(speed * 2, 8.0);
                break;
            case vsg::KEY_Down:
                speed = std::max(speed / 2, 0.125);
                break;
            default:
                return;
        }
        changed = true;
    }

    bool paused = false;
    bool follow = false;
    bool changed = false;
    double speed = 1;
    double seek = 0;  // requested jump [s]
};

int Replay(std::istream& in, ChSystem& sys, SCMTerrain* snow, std::shared_ptr<ChBody> chassis, size_t num_bodies) {
    if (num_bodies != sys.GetBodies().size()) {
        std::cerr << "This recording was made with a different version of the demo" << std::endl;
        return 1;
    }
    std::vector<Frame> frames;
    Frame next;
    while (ReadFrame(in, num_bodies, next))
        frames.push_back(next);
    if (frames.empty()) {
        std::cerr << "The recording is empty" << std::endl;
        return 1;
    }
    const double start = frames.front().time;
    const double end = frames.back().time;

    auto vis = chrono_types::make_shared<ChVisualSystemVSG>();
    vis->AttachSystem(&sys);
    vis->SetWindowTitle("ARTcar replay");
    vis->SetWindowSize(ChVector2i(1200, 800));
    vis->SetWindowPosition(ChVector2i(100, 100));
    vis->SetCameraVertical(CameraVerticalDir::Z);
    vis->AddCamera(ChVector3d(-2.5, -2.0, 1.8), ChVector3d(1.0, 0.0, 0.0));
    vis->SetCameraAngleDeg(40);
    vis->EnableSkyTexture(SkyMode::DOME);
    vis->SetLightIntensity(1.0f);
    vis->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
    vis->EnableShadows();
    PlanOverlay overlay(*vis, false);
    auto controls = chrono_types::make_shared<ReplayControls>();
    vis->AddEventHandler(controls);
    vis->Initialize();

    std::cout << "Replaying " << end - start << " s. Mouse: move the camera; F: follow the car; Space: pause; "
              << "R: restart; Left/Right: jump 2 s; Up/Down: speed" << std::endl;

    std::map<std::pair<int, int>, ChVector2i> dented;  // snow nodes to flatten again when going back in time
    size_t applied = 0;                               // number of frames applied
    double time = start;
    ChVector3d followed = chassis->GetPos();
    auto last = std::chrono::steady_clock::now();

    while (vis->Run()) {
        auto now = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(now - last).count();
        last = now;

        if (!controls->paused)
            time += controls->speed * elapsed;
        time = ChClamp(time + controls->seek, start, end);
        controls->seek = 0;
        if (controls->changed) {
            std::cout << (controls->paused ? "Paused" : "Playing") << " at " << time - start << " s, speed "
                      << controls->speed << (controls->follow ? ", following the car" : "") << std::endl;
            controls->changed = false;
        }

        // Going back in time: start over from the beginning
        if (applied > 0 && frames[applied - 1].time > time) {
            if (snow) {
                std::vector<SCMTerrain::NodeLevel> flat;
                for (const auto& n : dented)
                    flat.push_back({n.second, 0.0});
                snow->SetModifiedNodes(flat);
                dented.clear();
            }
            overlay.Clear();
            applied = 0;
        }

        // Snow and markers accumulate over frames; body poses are only needed from the latest one
        const Frame* latest = nullptr;
        PlanMarkers markers;
        while (applied < frames.size() && frames[applied].time <= time) {
            const Frame& frame = frames[applied++];
            latest = &frame;
            if (snow && !frame.nodes.empty()) {
                snow->SetModifiedNodes(frame.nodes);
                for (const auto& n : frame.nodes)
                    dented[{n.first.x(), n.first.y()}] = n.first;
            }
            const PlanMarkers& m = frame.markers;
            if (m.new_goal) {
                markers.goal = m.goal;
                markers.new_goal = true;
            }
            if (m.new_target) {
                markers.target = m.target;
                markers.new_target = true;
            }
            if (m.new_path) {
                markers.path = m.path;
                markers.new_path = true;
            }
        }

        if (latest) {
            const float* v = latest->poses.data();
            for (const auto& body : sys.GetBodies()) {
                body->SetPos(ChVector3d(v[0], v[1], v[2]));
                body->SetRot(ChQuaternion<>(v[3], v[4], v[5], v[6]).GetNormalized());
                v += 7;
            }
            sys.SetChTime(latest->time);
            // Twice: links refresh their visuals before recomputing their end points, so springs would lag one update
            sys.Update(UpdateFlags::UPDATE_ALL);
            sys.Update(UpdateFlags::UPDATE_ALL);
            overlay.Set(markers);
            overlay.Update();
        }

        ChVector3d position = chassis->GetPos();
        if (controls->follow) {
            ChVector3d move = position - followed;
            vis->SetCameraPosition(vis->GetCameraPosition() + move);
            vis->SetCameraTarget(vis->GetCameraTarget() + move);
        }
        followed = position;

        vis->BeginScene();
        vis->Render();
        vis->EndScene();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return 0;
}

#endif

// =============================================================================

// Initial vehicle position and orientation
// The tire bottoms are ~0.122 m below the chassis origin, so the car is dropped from a small height (starting lower
// would place the tires inside the terrain)
ChVector3d init_loc(0, 0, 0.25);
double init_yaw = 0;

// Tire model. TMEASY is a force-based model that is more realistic when driving, but at standstill its wheels
// chatter (spin direction flips every few steps) and the car creeps. RIGID (contact-based cylinders) stays put.
TireModelType tire_type = TireModelType::RIGID;

// Deformable snow (SCM terrain), enabled with --snow. The patch is offset forward so that most of it is ahead of the
// car. Outside the patch the snow is still simulated (at the height of the patch edge) but not drawn, so the depth
// camera sees no ground there. A larger patch or a finer grid slows the simulation down.
bool use_snow = false;
ChVector3d snow_center(4.0, 0.0, 0.0);
double snow_size_x = 14;     // patch length [m]
double snow_size_y = 8;      // patch width [m]
double snow_spacing = 0.04;  // grid resolution [m]

// Snow soil parameters. Packed snow, tuned for this light car. Exponent, cohesion and friction angle follow J.Y. Wong's
// "U.S. snow" ("Theory of Ground Vehicles"); the frictional modulus is raised from that loose-snow value, in which these
// small wheels bog down, and the low damping keeps the contact stable.
const double soil_Kphi = 2e6;          // Bekker Kphi
const double soil_Kc = 4.37e3;         // Bekker Kc
const double soil_n = 1.6;             // Bekker n exponent
const double soil_cohesion = 1.03e3;   // Mohr cohesive limit (Pa)
const double soil_friction = 19.7;     // Mohr friction limit (degrees)
const double soil_janosi = 0.015;      // Janosi shear coefficient (m)
const double soil_elastic_K = 2e7;     // Elastic stiffness (Pa/m)
const double soil_damping_R = 3e3;     // Damping (Pa s/m)

// Friction coefficient of the rigid ground
const float ground_friction = 0.9f;

// Fastest change of the steering input (full range is -1 to 1). Like a servo, the steering cannot jump: applying a new
// angle instantly can flip the ARTcar's steering linkage over (wheels turned past 90 degrees), which makes the car spin,
// especially on snow.
double steering_rate = 3;  // [1/s]

// Depth camera mounting: above the front axle, in the chassis reference frame (front axle is at x ~= 0.1426 m)
ChVector3d cam_offset(0.1426, 0.0, 0.12);

// Depth camera parameters
unsigned int cam_width = 320;
unsigned int cam_height = 240;
float cam_hfov = CH_PI / 3;  // [rad]
float cam_max_depth = 20;    // [m]
float cam_rate = 15;         // [Hz]

// Rates and step
double step_size = 2e-3;
double ros_rate = 50;  // rate at which the ROS manager is serviced [Hz]
double t_end = 1000;  // used only when run-time visualization is not available

// Run-time visualization
bool show_depth_image = true;  // also show the depth camera image in its own window
double render_fps = 50;

// =============================================================================

int main(int argc, char* argv[]) {
    std::cout << "Copyright (c) 2025 projectchrono.org\nChrono version: " << CHRONO_VERSION << std::endl << std::endl;

    // Data directories of the Chrono installation this was built against
    SetChronoDataPath(CHRONO_DATA_DIR);
    SetVehicleDataPath(CHRONO_VEHICLE_DATA_DIR);

    std::string record_file;
    std::string replay_file;
    std::string default_record_file = "sim_recording.bin";
    if (const char* log_dir = std::getenv("UGV_LOG_DIR"))
        default_record_file = std::string(log_dir) + "/" + default_record_file;
    if (const char* env = std::getenv("CHRONO_RECORD")) {
        if (std::string(env) != "" && std::string(env) != "0")
            record_file = default_record_file;
    }

    for (int i = 1; i < argc; i++) {
        std::string arg(argv[i]);
        std::string value = arg.substr(std::min(arg.size(), arg.find('=') + 1));
        std::string flag = value;
        std::transform(flag.begin(), flag.end(), flag.begin(), [](unsigned char c) { return std::tolower(c); });
        if (arg == "--snow" || (arg.rfind("--snow=", 0) == 0 && (flag == "true" || flag == "1"))) {
            use_snow = true;
        } else if (arg.rfind("--snow=", 0) == 0 && (flag == "false" || flag == "0")) {
            use_snow = false;
        } else if (arg == "--record") {
            record_file = default_record_file;
        } else if (arg.rfind("--record=", 0) == 0 && !value.empty()) {
            record_file = value;
        } else if (arg.rfind("--replay=", 0) == 0 && !value.empty()) {
            replay_file = value;
        } else {
            std::cerr << "Unknown argument: " << arg << "\nUsage: " << argv[0]
                      << " [--snow[=true|false]] [--record[=file]] [--replay=file]" << std::endl;
            return 1;
        }
    }

    // A replay takes the terrain type from the recording
    std::ifstream replay;
    uint32_t replay_bodies = 0;
    if (!replay_file.empty()) {
        replay.open(replay_file, std::ios::binary);
        char magic[sizeof(recording_magic)] = {};
        uint8_t snow_flag = 0;
        if (!replay.read(magic, sizeof(magic)) || std::memcmp(magic, recording_magic, sizeof(magic)) != 0 ||
            !Read(replay, snow_flag) || !Read(replay, replay_bodies)) {
            std::cerr << "Cannot read a recording from " << replay_file << std::endl;
            return 1;
        }
        use_snow = snow_flag != 0;
    }
    std::cout << "Terrain: " << (use_snow ? "deformable snow" : "rigid") << std::endl;

    // ----------------------
    // Vehicle and terrain
    // ----------------------

    ARTcar car;
    car.SetContactMethod(ChContactMethod::NSC);
    car.SetChassisCollisionType(CollisionType::PRIMITIVES);  // chassis plate collides with obstacles
    car.SetChassisFixed(false);
    car.SetInitPosition(ChCoordsys<>(init_loc, QuatFromAngleZ(init_yaw)));
    car.SetTireType(tire_type);
    car.SetTireStepSize(step_size);
    car.SetMaxMotorVoltageRatio(0.16);
    // The torque that suits rigid ground cannot overcome the sinkage resistance of snow, so the motor gets more there
    const double stall_torque = use_snow ? 1.8 : 0.3;
    car.SetStallTorque(stall_torque);
    car.SetTireRollingResistance(0.06);
    car.Initialize();

    car.SetChassisVisualizationType(VisualizationType::PRIMITIVES);
    car.SetSuspensionVisualizationType(VisualizationType::PRIMITIVES);
    car.SetSteeringVisualizationType(VisualizationType::PRIMITIVES);
    car.SetWheelVisualizationType(VisualizationType::PRIMITIVES);
    car.SetTireVisualizationType(VisualizationType::PRIMITIVES);

    auto sys = car.GetSystem();
    sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);

    auto chassis = car.GetChassisBody();
    chassis->SetName("artcar_chassis");

    // Terrain: rigid ground, or deformable snow. In both cases the surface is at z = 0 and "world" is a fixed body at
    // the origin, used as the root of the transform tree.
    std::unique_ptr<ChTerrain> terrain;
    SCMTerrain* snow_terrain = nullptr;
    std::shared_ptr<ChBody> world;
    if (use_snow) {
        auto snow = std::make_unique<SCMTerrain>(sys);
        snow->SetReferenceFrame(ChCoordsys<>(snow_center, QUNIT));
        snow->SetSoilParameters(soil_Kphi, soil_Kc, soil_n, soil_cohesion, soil_friction, soil_janosi, soil_elastic_K,
                                soil_damping_R);
        // Only cast rays under the wheels (much faster; the chassis and obstacles do not deform the snow)
        for (auto& axle : car.GetVehicle().GetAxles()) {
            for (auto& wheel : axle->GetWheels())
                snow->AddActiveDomain(wheel->GetSpindle(), VNULL, ChVector3d(0.2, 0.15, 0.2));
        }
        snow->SetColor(ChColor(0.9f, 0.92f, 0.95f));
        snow->SetPlotType(SCMTerrain::PLOT_NONE, 0, 1);
        snow->SetMeshWireframe(false);
        snow->Initialize(snow_size_x, snow_size_y, snow_spacing);
        snow_terrain = snow.get();
        terrain = std::move(snow);

        world = chrono_types::make_shared<ChBody>();
        world->SetFixed(true);
        sys->AddBody(world);
    } else {
        auto patch_mat = chrono_types::make_shared<ChContactMaterialNSC>();
        patch_mat->SetFriction(ground_friction);
        patch_mat->SetRestitution(0.01f);
        auto rigid = std::make_unique<RigidTerrain>(sys);
        auto patch = rigid->AddPatch(patch_mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 100, 100);
        patch->SetColor(ChColor(0.8f, 0.8f, 0.5f));
        rigid->Initialize();
        world = patch->GetGroundBody();
        terrain = std::move(rigid);
    }
    world->SetName("world");

    // The hill is added to the ground body (not as a body of its own), so that earlier recordings still replay
    use_hill = !use_snow;
    if (use_hill) {
        auto hill_mat = chrono_types::make_shared<ChContactMaterialNSC>();
        hill_mat->SetFriction(ground_friction);
        hill_mat->SetRestitution(0.01f);
        auto mesh = MakeHillMesh();
        const ChFrame<> frame = ChFrame<>(world->GetPos(), world->GetRot()).GetInverse();  // mesh is in world coords

        auto visual = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
        visual->SetMesh(mesh);
        visual->SetMutable(false);
        visual->SetColor(ChColor(0.45f, 0.6f, 0.3f));
        world->AddVisualShape(visual, frame);

        world->AddCollisionShape(
            chrono_types::make_shared<ChCollisionShapeTriangleMesh>(hill_mat, mesh, true, false, 0.002), frame);
        sys->GetCollisionSystem()->UnbindItem(world);
        sys->GetCollisionSystem()->BindItem(world);
    }

    // A few obstacles so the depth image has something to see. They are fixed, collidable boxes: the first one is
    // directly ahead of the car so that driving straight ahead hits it, the others alternate left/right.
    auto obstacle_mat = chrono_types::make_shared<ChContactMaterialNSC>();
    obstacle_mat->SetFriction(0.5f);
    obstacle_mat->SetRestitution(0.1f);
    for (int i = 0; i < 5; i++) {
        auto box = chrono_types::make_shared<ChBodyEasyBox>(0.4, 0.4, 0.6, 1000, true, true, obstacle_mat);
        box->SetPos({2.0 + 1.5 * i, (i == 0 ? 0.0 : (i % 2 ? 0.6 : -0.6)), 0.3});
        box->SetFixed(true);
        sys->AddBody(box);
    }

    if (!replay_file.empty()) {
#if defined(CHRONO_VSG) && !defined(_WIN32)
        return Replay(replay, *sys, snow_terrain, chassis, replay_bodies);
#else
        std::cerr << "Replay needs Chrono::VSG (not supported on Windows)" << std::endl;
        return 1;
#endif
    }

    // Basic driver: its inputs are set from the ROS topic
    auto driver = chrono_types::make_shared<ChDriver>(car.GetVehicle());

    // Hold the brakes until the first /input/driver_inputs message arrives, so the car stays put after the drop.
    // Every received message overwrites braking, so publish braking: 0.0 to release.
    driver->SetBraking(1.0);

    // ----------------------
    // Depth camera
    // ----------------------

    auto sensor_manager = chrono_types::make_shared<ChSensorManager>(sys);
    sensor_manager->scene->AddPointLight({0, 0, 100}, {1.5f, 1.5f, 1.5f}, 500);
    sensor_manager->scene->SetAmbientLight({0.4f, 0.4f, 0.4f});

    auto depth_cam = chrono_types::make_shared<ChDepthCamera>(chassis, cam_rate, ChFrame<>(cam_offset, QUNIT),
                                                              cam_width, cam_height, cam_hfov, cam_max_depth);
    depth_cam->SetName("depth_camera");
    // NOTE: the depth camera already has an access filter internally; do not add another one
    if (show_depth_image)
        depth_cam->PushFilter(chrono_types::make_shared<ChFilterVisualize>(cam_width, cam_height, "Depth Camera"));
    sensor_manager->AddSensor(depth_cam);

    // ----------------------
    // ROS
    // ----------------------

    auto ros_manager = chrono_types::make_shared<ChROSManager>();

    // Simulation clock (/clock)
    ros_manager->RegisterHandler(chrono_types::make_shared<ChROSClockHandler>());

    // Point cloud from the depth camera (/pointcloud)
    ros_manager->RegisterHandler(
        chrono_types::make_shared<ChROSDepthPointCloudHandler>(cam_rate, depth_cam, "/pointcloud"));

    // Driver inputs (steering, throttle, braking) subscriber (/input/driver_inputs)
    ros_manager->RegisterHandler(
        chrono_types::make_shared<ChROSDriverInputsHandler>(ros_rate, driver, "/input/driver_inputs"));

    // Odometry of the chassis: /odom/pose, /odom/twist, /odom/accel
    ros_manager->RegisterHandler(chrono_types::make_shared<ChROSBodyHandler>(ros_rate, chassis, "/odom"));

    // Transforms: world -> chassis (dynamic), chassis -> depth camera (static)
    auto tf_handler = chrono_types::make_shared<ChROSTFHandler>(100);
    tf_handler->AddTransform(world, "world", chassis, chassis->GetName());
    tf_handler->AddSensor(depth_cam, chassis->GetName(), depth_cam->GetName());
    ros_manager->RegisterHandler(tf_handler);

    ros_manager->Initialize();

    // ----------------------
    // Run-time visualization (VSG chase camera)
    // ----------------------

#ifdef CHRONO_VSG
    auto vis = chrono_types::make_shared<ChWheeledVehicleVisualSystemVSG>();
    vis->SetWindowTitle("ARTcar depth camera + ROS");
    vis->SetWindowSize(ChVector2i(1200, 800));
    vis->SetWindowPosition(ChVector2i(100, 100));
    vis->SetChaseCamera(ChVector3d(0.0, 0.0, 0.3), 1.2, 0.2);
    vis->AttachVehicle(&car.GetVehicle());
    vis->EnableSkyTexture(SkyMode::DOME);
    vis->SetCameraAngleDeg(40);
    vis->SetLightIntensity(1.0f);
    vis->SetLightDirection(1.5 * CH_PI_2, CH_PI_4);
    vis->EnableShadows();
    #ifndef _WIN32
    PlanOverlay plan_overlay(*vis, true);
    #endif
    vis->Initialize();
#else
    std::cout << "Chrono::VSG not available: running without run-time visualization" << std::endl;
#endif

    // ----------------------
    // Simulation loop
    // ----------------------

    const int ros_steps = std::max(1, static_cast<int>(std::round(1.0 / (ros_rate * step_size))));
    int step_number = 0;
    double time = 0;

    const int render_steps = std::max(1, static_cast<int>(std::ceil(1.0 / (render_fps * step_size))));

    std::unique_ptr<Recorder> recorder;
    if (!record_file.empty())
        recorder = std::make_unique<Recorder>(record_file, use_snow, *sys);

    double steering = 0;  // steering input applied to the vehicle

    // A recorded run also gets a log of the dynamics and the run settings, next to the recording
    const int log_steps = std::max(1, static_cast<int>(std::round(0.02 / step_size)));
    std::unique_ptr<DynamicsLog> dynamics_log;
    if (!record_file.empty()) {
        auto slash = record_file.find_last_of("/\\");
        const std::string dir = slash == std::string::npos ? "" : record_file.substr(0, slash + 1);
        dynamics_log = std::make_unique<DynamicsLog>(dir + "sim_dynamics.csv", car, terrain.get(), snow_terrain);

        std::ofstream info(dir + "sim_run_info.json");
        info << "{\n  \"snow\": " << (use_snow ? "true" : "false");
        auto put = [&info](const char* name, double value) { info << ",\n  \"" << name << "\": " << value; };
        if (use_snow) {
            put("soil_bekker_Kphi", soil_Kphi);
            put("soil_bekker_Kc", soil_Kc);
            put("soil_bekker_n", soil_n);
            put("soil_mohr_cohesion_Pa", soil_cohesion);
            put("soil_mohr_friction_deg", soil_friction);
            put("soil_janosi_shear_m", soil_janosi);
            put("soil_elastic_stiffness_Pa_per_m", soil_elastic_K);
            put("soil_damping_Pa_s_per_m", soil_damping_R);
            put("snow_grid_spacing_m", snow_spacing);
        } else {
            put("ground_friction", ground_friction);
        }
        put("stall_torque_Nm", stall_torque);
        put("vehicle_mass_kg", car.GetVehicle().GetMass());
        put("wheel_radius_m", car.GetVehicle().GetWheel(0, VehicleSide::LEFT)->GetTire()->GetRadius());
        // Measured: ChVehicle::GetWheelbase() is not right for this model
        put("wheelbase_m", (car.GetVehicle().GetWheel(0, VehicleSide::LEFT)->GetPos() -
                            car.GetVehicle().GetWheel(1, VehicleSide::LEFT)->GetPos())
                               .Length());
        put("steering_rate_per_s", steering_rate);
        put("step_size_s", step_size);
        put("log_period_s", log_steps * step_size);
        put("start_x_m", init_loc.x());
        put("start_y_m", init_loc.y());
        put("start_yaw_rad", init_yaw);
        info << "\n}\n";
    }

    ChRealtimeStepTimer realtime_timer;
#ifdef CHRONO_VSG
    while (vis->Run()) {
#else
    while (time < t_end) {
#endif
        time = sys->GetChTime();

        DriverInputs driver_inputs = driver->GetInputs();
        const double steering_requested = driver_inputs.m_steering;
        steering += ChClamp(driver_inputs.m_steering - steering, -steering_rate * step_size, steering_rate * step_size);
        driver_inputs.m_steering = steering;

        PlanMarkers markers;
#ifdef CHRONO_VSG
        if (step_number % render_steps == 0) {
    #ifndef _WIN32
            markers = plan_overlay.Update();
    #endif
            vis->BeginScene();
            vis->Render();
            vis->EndScene();
        }
        vis->Synchronize(time, driver_inputs);
#endif
        if (recorder && step_number % render_steps == 0)
            recorder->AddFrame(time, markers);
        if (dynamics_log && step_number % log_steps == 0) {
            Commands commands;
#if defined(CHRONO_VSG) && !defined(_WIN32)
            commands = plan_overlay.GetCommands();
#endif
            dynamics_log->Add(time, steering_requested, driver_inputs, commands);
        }

        driver->Synchronize(time);
        terrain->Synchronize(time);
        car.Synchronize(time, driver_inputs, *terrain);

        sensor_manager->Update();

        if (step_number % ros_steps == 0) {
            if (!ros_manager->Update(time, ros_steps * step_size))
                break;
        }

        driver->Advance(step_size);
        terrain->Advance(step_size);
        car.Advance(step_size);
        if (recorder && snow_terrain)
            recorder->AddNodes(snow_terrain->GetModifiedNodes());
#ifdef CHRONO_VSG
        vis->Advance(step_size);
#endif

        step_number++;
        realtime_timer.Spin(step_size);
    }

    return 0;
}
