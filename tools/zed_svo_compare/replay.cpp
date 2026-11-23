// Copyright (c) 2026 Paul N. Beuchat. MIT License.
#include <sl/Camera.hpp>

#include <isaac_ros_visual_slam_interfaces/msg/visual_slam_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <thread>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using CameraInfo = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;
using Imu = sensor_msgs::msg::Imu;
using Odometry = nav_msgs::msg::Odometry;
using Status = isaac_ros_visual_slam_interfaces::msg::VisualSlamStatus;
using Stamp = builtin_interfaces::msg::Time;
using TransformStamped = geometry_msgs::msg::TransformStamped;

constexpr char body[] = "zed_svo_body";
constexpr char odom[] = "zed_svo_odom";
constexpr char imu_frame[] = "zed_svo_imu";
constexpr std::array<const char*, 2> eyes{"zed_svo_left_optical", "zed_svo_right_optical"};
constexpr uint64_t second = 1000000000;
constexpr double deg_to_rad = 0.017453292519943295;
const tf2::Transform body_from_left(tf2::Quaternion(-0.5, 0.5, -0.5, 0.5));

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void check(sl::ERROR_CODE code, const char* operation) {
  if (code != sl::ERROR_CODE::SUCCESS) {
    throw std::runtime_error(std::string(operation) + ": " + sl::toString(code).c_str());
  }
}

Stamp ros_stamp(uint64_t ns) {
  require(ns > 0 && ns / second <= std::numeric_limits<int32_t>::max(),
          "SVO stamp does not fit a positive ROS Time");
  Stamp stamp;
  stamp.sec = static_cast<int32_t>(ns / second);
  stamp.nanosec = static_cast<uint32_t>(ns % second);
  return stamp;
}

uint64_t stamp_ns(const Stamp& stamp) {
  require(stamp.sec >= 0 && stamp.nanosec < second, "invalid upstream timestamp");
  return static_cast<uint64_t>(stamp.sec) * second + stamp.nanosec;
}

std::ofstream ledger(const std::filesystem::path& path, const char* header) {
  std::ofstream stream;
  stream.exceptions(std::ios::badbit | std::ios::failbit);
  stream.open(path);
  stream << std::setprecision(std::numeric_limits<double>::max_digits10) << header << '\n';
  return stream;
}

tf2::Transform sdk_transform(const sl::Transform& transform) {
  const auto t = transform.getTranslation();
  const auto q = transform.getOrientation();
  tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
  require(std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(t.z) &&
          std::abs(rotation.length2() - 1.0) < 0.01, "invalid SDK rigid transform");
  return tf2::Transform(rotation.normalized(), tf2::Vector3(t.x, t.y, t.z));
}

TransformStamped child_tf(const char* frame, const tf2::Transform& transform) {
  TransformStamped message;
  message.header.frame_id = body;
  message.child_frame_id = frame;
  message.transform = tf2::toMsg(transform);
  return message;
}

CameraInfo info(const sl::CameraParameters& cal, const char* frame, double baseline) {
  require(cal.image_size.width > 0 && cal.image_size.height > 0 &&
          std::isfinite(cal.fx) && std::isfinite(cal.fy) && cal.fx > 0 && cal.fy > 0 &&
          std::isfinite(cal.cx) && std::isfinite(cal.cy), "invalid rectified SDK intrinsics");
  CameraInfo message;
  message.header.frame_id = frame;
  message.width = cal.image_size.width;
  message.height = cal.image_size.height;
  message.distortion_model = "plumb_bob";
  message.d.assign(5, 0.0);
  message.k = {cal.fx, 0, cal.cx, 0, cal.fy, cal.cy, 0, 0, 1};
  message.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  message.p = {cal.fx, 0, cal.cx, -static_cast<double>(cal.fx) * baseline,
               0, cal.fy, cal.cy, 0, 0, 0, 1, 0};
  return message;
}

void write_pose(std::ostream& stream, uint64_t ns, const geometry_msgs::msg::Pose& pose) {
  const auto& p = pose.position;
  const auto& q = pose.orientation;
  stream << ns << ',' << p.x << ',' << p.y << ',' << p.z << ',' << q.x << ',' << q.y
         << ',' << q.z << ',' << q.w << '\n';
}

class IsaacReplay {
 public:
  IsaacReplay(std::array<CameraInfo, 2> camera_info, const std::vector<TransformStamped>& rig,
              bool vio, std::ostream& poses, std::ostream& statuses)
      : info_(std::move(camera_info)), node_(std::make_shared<rclcpp::Node>("svo_replay", "/zed_svo_experiment")),
        rig_(*node_) {
    const auto input_qos = rclcpp::QoS(64).reliable();
    for (size_t i = 0; i < eyes.size(); ++i) {
      images_[i] = node_->create_publisher<Image>("visual_slam/image_" + std::to_string(i), input_qos);
      infos_[i] = node_->create_publisher<CameraInfo>("visual_slam/camera_info_" + std::to_string(i), input_qos);
    }
    if (vio) imu_ = node_->create_publisher<Imu>("visual_slam/imu", input_qos);
    pose_ = node_->create_subscription<Odometry>("visual_slam/tracking/odometry", input_qos,
      [&poses](const Odometry& message) {
        require(message.header.frame_id == odom && message.child_frame_id == body, "unexpected Isaac pose frame");
        write_pose(poses, stamp_ns(message.header.stamp), message.pose.pose);
      });
    status_ = node_->create_subscription<Status>("visual_slam/status", input_qos,
      [&statuses](const Status& message) {
        statuses << stamp_ns(message.header.stamp) << ',' << static_cast<int>(message.vo_state) << '\n';
      });
    rig_.sendTransform(rig);
    executor_.add_node(node_);
    const auto deadline = Clock::now() + 30s;
    while (rclcpp::ok() && Clock::now() < deadline) {
      auto matched = [](const auto& publisher) {
        const auto count = publisher->get_subscription_count();
        require(count <= 1, "multiple replay input subscribers in experiment domain");
        return count == 1;
      };
      require(pose_->get_publisher_count() <= 1 && status_->get_publisher_count() <= 1,
              "multiple estimator output publishers in experiment domain");
      if (pose_->get_publisher_count() == 1 && status_->get_publisher_count() == 1 &&
          matched(images_[0]) && matched(images_[1]) && matched(infos_[0]) && matched(infos_[1]) &&
          (!vio || matched(imu_))) return;
      pause_until(Clock::now() + 20ms);
    }
    throw std::runtime_error("Isaac replay endpoints did not match");
  }

  void pause_until(Clock::time_point time) {
    while (rclcpp::ok() && Clock::now() < time) {
      executor_.spin_some();
      std::this_thread::sleep_until(std::min(time, Clock::now() + 1ms));
    }
    require(rclcpp::ok(), "replay interrupted");
  }

  void publish_calibration(uint64_t ns) {
    for (size_t i = 0; i < eyes.size(); ++i) {
      info_[i].header.stamp = ros_stamp(ns);
      infos_[i]->publish(info_[i]);
    }
  }

  void publish_pair(const std::array<sl::Mat, 2>& images, uint64_t ns) {
    for (size_t i = 0; i < eyes.size(); ++i) {
      const auto& src = images[i];
      Image message;
      message.header = info_[i].header;
      message.header.stamp = ros_stamp(ns);
      message.width = info_[i].width;
      message.height = info_[i].height;
      message.encoding = "mono8";
      message.step = message.width;
      message.data.resize(static_cast<size_t>(message.width) * message.height);
      const auto stride = src.getStepBytes(sl::MEM::CPU);
      const auto* rows = src.getPtr<sl::uchar1>(sl::MEM::CPU);
      require(rows && stride >= message.width, "invalid SDK mono8 buffer");
      for (size_t y = 0; y < message.height; ++y) {
        std::copy_n(rows + y * stride, message.width, message.data.begin() + y * message.step);
      }
      images_[i]->publish(message);
    }
  }

  void publish_imu(const Imu& imu) { imu_->publish(imu); }

 private:
  std::array<CameraInfo, 2> info_;
  rclcpp::Node::SharedPtr node_;
  tf2_ros::StaticTransformBroadcaster rig_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::array<rclcpp::Publisher<Image>::SharedPtr, 2> images_;
  std::array<rclcpp::Publisher<CameraInfo>::SharedPtr, 2> infos_;
  rclcpp::Publisher<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Odometry>::SharedPtr pose_;
  rclcpp::Subscription<Status>::SharedPtr status_;
};

Imu make_imu(const sl::SensorsData::IMUData& sample, uint64_t ns) {
  const auto w = sample.angular_velocity;
  const auto a = sample.linear_acceleration;
  require(std::isfinite(w.x) && std::isfinite(w.y) && std::isfinite(w.z) &&
          std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z), "invalid SDK IMU sample");
  Imu message;
  message.header.frame_id = imu_frame;
  message.header.stamp = ros_stamp(ns);
  message.orientation_covariance[0] = -1;
  message.angular_velocity.x = w.x * deg_to_rad;
  message.angular_velocity.y = w.y * deg_to_rad;
  message.angular_velocity.z = w.z * deg_to_rad;
  message.linear_acceleration.x = a.x;
  message.linear_acceleration.y = a.y;
  message.linear_acceleration.z = a.z;
  return message;
}

void replay(bool isaac, bool vio, const std::filesystem::path& svo,
            const std::filesystem::path& settings, const std::filesystem::path& output, double rate) {
  require(svo.extension() == ".svo2" && std::filesystem::is_regular_file(svo), "a regular .svo2 file is required");
  require(std::filesystem::is_directory(settings), "a directory with the replay calibration is required");
  require(std::string(sl::Camera::getSDKVersion().c_str()) == "5.6.0", "ZED SDK 5.6.0 is required");

  sl::Camera camera;
  sl::InitParameters init;
  init.input.setFromSVOFile(svo.c_str());
  init.optional_settings_path = settings.c_str();
  init.svo_real_time_mode = false;
  init.camera_disable_self_calib = true;
  init.depth_mode = sl::DEPTH_MODE::NONE;
  init.depth_stabilization = 0;
  init.coordinate_units = sl::UNIT::METER;
  init.coordinate_system = sl::COORDINATE_SYSTEM::IMAGE;
  check(camera.open(init), "open SVO2");
  const auto metadata = camera.getCameraInformation();
  require(metadata.camera_model == sl::MODEL::ZED2i, "a ZED 2i recording is required");
  require(std::filesystem::is_regular_file(settings / ("SN" + std::to_string(metadata.serial_number) + ".conf")),
          "the recording's calibration file must exist in the requested private settings directory");
  const auto& cal = metadata.camera_configuration.calibration_parameters;
  const auto left_from_right = sdk_transform(cal.stereo_transform);
  const double baseline = cal.getCameraBaseline();
  require(std::isfinite(baseline) && baseline > 0 &&
          (left_from_right.getOrigin() - tf2::Vector3(baseline, 0, 0)).length() < 0.0001 &&
          left_from_right.getRotation().getAngleShortestPath() < 0.001,
          "unexpected SDK rectified stereo transform");
  const auto body_from_imu = body_from_left * sdk_transform(metadata.sensors_configuration.camera_imu_transform);
  const std::array<CameraInfo, 2> camera_info{
    info(cal.left_cam, eyes[0], 0), info(cal.right_cam, eyes[1], baseline)};
  const std::vector<TransformStamped> rig{
    child_tf(eyes[0], body_from_left), child_tf(eyes[1], body_from_left * left_from_right),
    child_tf(imu_frame, body_from_imu)};

  auto intrinsics = ledger(output / "intrinsics.csv", "frame,width,height,fx,fy,cx,cy,tx");
  for (const auto& m : camera_info) {
    intrinsics << m.header.frame_id << ',' << m.width << ',' << m.height << ',' << m.k[0] << ','
               << m.k[4] << ',' << m.k[2] << ',' << m.k[5] << ',' << m.p[3] << '\n';
  }
  intrinsics.close();
  auto extrinsics = ledger(output / "extrinsics.csv", "frame,x_m,y_m,z_m,qx,qy,qz,qw");
  for (const auto& m : rig) {
    const auto& t = m.transform.translation;
    const auto& q = m.transform.rotation;
    extrinsics << m.child_frame_id << ',' << t.x << ',' << t.y << ',' << t.z << ','
               << q.x << ',' << q.y << ',' << q.z << ',' << q.w << '\n';
  }
  extrinsics.close();

  auto frames = ledger(output / "frames.csv", "svo_position,image_ns,imu_batch_count");
  auto imu = ledger(output / "imu.csv", "imu_ns,gx_rad_s,gy_rad_s,gz_rad_s,ax_m_s2,ay_m_s2,az_m_s2");
  auto poses = ledger(output / "poses.csv", "pose_ns,x_m,y_m,z_m,qx,qy,qz,qw");
  auto statuses = ledger(output / "status.csv", "status_ns,state");
  std::unique_ptr<IsaacReplay> publisher;
  if (isaac) {
    publisher = std::make_unique<IsaacReplay>(camera_info, rig, vio, poses, statuses);
  } else {
    sl::PositionalTrackingParameters tracking;
    tracking.mode = sl::POSITIONAL_TRACKING_MODE::GEN_3;
    tracking.enable_area_memory = false;
    tracking.enable_pose_smoothing = false;
    tracking.enable_imu_fusion = vio;
    tracking.set_floor_as_origin = false;
    tracking.set_gravity_as_origin = false;
    check(camera.enablePositionalTracking(tracking), "enable SDK GEN_3 tracking");
  }

  const int count = camera.getSVONumberOfFrames();
  require(count > 0, "recording has no frames");
  std::array<sl::Mat, 2> images;
  std::vector<sl::SensorsData> batch;
  std::deque<Imu> pending_imu;
  uint64_t previous = 0, imu_previous = 0, origin = 0;
  Clock::time_point start;
  auto deadline = [&](uint64_t ns) {
    const auto offset = std::chrono::duration<double, std::nano>(
        (static_cast<int64_t>(ns) - static_cast<int64_t>(origin)) / rate);
    return start + std::chrono::duration_cast<Clock::duration>(offset);
  };
  auto publish_imu = [&](const Imu& message) {
    publisher->pause_until(deadline(stamp_ns(message.header.stamp)));
    publisher->publish_imu(message);
  };
  double max_accel = 0;
  for (int position = 0; position < count; ++position) {
    check(camera.grab(), "decode next recorded pair");
    require(camera.getSVOPosition() == position, "SDK skipped or repeated an SVO position");
    const uint64_t image_ns = camera.getTimestamp(sl::TIME_REFERENCE::IMAGE).getNanoseconds();
    require(image_ns > previous, "SDK image timestamps did not increase");
    previous = image_ns;
    check(camera.retrieveImage(images[0], sl::VIEW::LEFT_GRAY), "retrieve rectified left mono8");
    check(camera.retrieveImage(images[1], sl::VIEW::RIGHT_GRAY), "retrieve rectified right mono8");
    for (size_t i = 0; i < eyes.size(); ++i) {
      require(images[i].getDataType() == sl::MAT_TYPE::U8_C1 &&
              images[i].getWidth() == camera_info[i].width && images[i].getHeight() == camera_info[i].height,
              "SDK image differs from rectified calibration geometry");
    }

    batch.clear();
    check(camera.getSensorsDataBatch(batch), "retrieve recorded IMU batch");
    frames << position << ',' << image_ns << ',' << batch.size() << '\n';
    bool seed_imu = false;
    if (publisher && position == 0) {
      origin = image_ns;
      start = Clock::now() + 400ms;
      if (vio && !batch.empty() && batch.front().imu.timestamp.getNanoseconds() <= image_ns) {
        origin = batch.front().imu.timestamp.getNanoseconds();
        seed_imu = true;
      } else {
        publisher->publish_calibration(image_ns);
      }
    }
    // Only retain samples newer than the current image. Some first batches carry
    // seconds of recorded IMU pre-roll that can be sent directly in stamp order.
    while (!pending_imu.empty() && stamp_ns(pending_imu.front().header.stamp) <= image_ns) {
      publish_imu(pending_imu.front());
      pending_imu.pop_front();
    }
    for (const auto& sensor : batch) {
      const auto ns = sensor.imu.timestamp.getNanoseconds();
      require(sensor.imu.is_available && ns > imu_previous, "SVO IMU unavailable or nonincreasing");
      imu_previous = ns;
      const auto message = make_imu(sensor.imu, ns);
      const auto& g = message.angular_velocity;
      const auto& a = message.linear_acceleration;
      max_accel = std::max(max_accel, std::hypot(a.x, a.y, a.z));
      imu << ns << ',' << g.x << ',' << g.y << ',' << g.z << ',' << a.x << ',' << a.y << ',' << a.z << '\n';
      if (!isaac || !vio) continue;
      if (ns > image_ns) {
        require(pending_imu.size() < 256, "too many IMU samples ahead of stereo");
        pending_imu.push_back(message);
      } else if (seed_imu) {
        // Isaac waits for a genuine IMU sample and both camera calibrations.
        publisher->publish_imu(message);
        publisher->pause_until(Clock::now() + 20ms);
        publisher->publish_calibration(image_ns);
        publisher->pause_until(Clock::now() + 250ms);
        seed_imu = false;
      } else {
        publish_imu(message);
      }
    }
    if (publisher) {
      publisher->pause_until(deadline(image_ns));
      publisher->publish_calibration(image_ns);
      publisher->publish_pair(images, image_ns);
    } else {
      sl::Pose pose;
      const auto state = camera.getPosition(pose, sl::REFERENCE_FRAME::WORLD);
      statuses << image_ns << ',' << sl::toString(state).c_str() << '\n';
      if (state == sl::POSITIONAL_TRACKING_STATE::OK) {
        const auto pose_ns = pose.timestamp.getNanoseconds();
        require(pose_ns == image_ns, "SDK OK pose has a different SVO image timestamp");
        geometry_msgs::msg::Pose message;
        tf2::toMsg(body_from_left * sdk_transform(pose.pose_data) * body_from_left.inverse(), message);
        write_pose(poses, pose_ns, message);
      }
    }
  }
  require(!vio || max_accel > 1.0, "no usable recorded acceleration for VIO");
  if (publisher) {
    while (!pending_imu.empty()) {
      publish_imu(pending_imu.front());
      pending_imu.pop_front();
    }
    publisher->pause_until(Clock::now() + 2s);
  }
  frames.close();
  imu.close();
  poses.close();
  statuses.close();
  camera.close();
  std::cout << "Completed " << count << " recorded pairs\n";
}
}  // namespace

int main(int argc, char** argv) {
  try {
    require(argc == 7, "usage: zed_svo_replay isaac|zed vo|vio RECORDING SETTINGS OUTPUT RATE");
    const std::string estimator(argv[1]), mode(argv[2]);
    require(estimator == "isaac" || estimator == "zed", "unknown estimator");
    require(mode == "vo" || mode == "vio", "unknown mode");
    const auto rate = std::stod(argv[6]);
    require(std::isfinite(rate) && rate >= 0.1 && rate <= 1.0, "rate must be between 0.1 and 1");
    if (estimator == "isaac") rclcpp::init(0, nullptr);
    replay(estimator == "isaac", mode == "vio", argv[3], argv[4], argv[5], rate);
    if (estimator == "isaac") rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
