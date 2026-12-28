// Isolated plant for the installed controller plugin. No hardware manager or
// driver.
#include <mujoco/mujoco.h>

#include <chrono>
#include <controller_interface/controller_interface.hpp>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iostream>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_loader.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <stdexcept>
#include <thread>

#include "custom_dog_control/control/JointCommandUtils.hpp"
#include "custom_dog_control/diagnostics/SimulationPeak.hpp"

namespace {
using namespace custom_dog_control;
using Controller = controller_interface::ControllerInterface;
using Timer = std::chrono::steady_clock;
using namespace std::chrono_literals;
using JointArray = std::array<double, kJointCount>;

struct Motors {
  JointSample state{};
  HybridJointCommand command{}, active{};
  JointArray limits{}, coulomb{}, viscous{};
  std::deque<std::pair<int, HybridJointCommand>> packets;
  std::vector<hardware_interface::CommandInterface> cmd;
  std::vector<hardware_interface::StateInterface> sense;
  SimulationPeak motion_peak;
  double mode{}, peak{};
  int delay_ms{};

  void connect(Controller& controller, const mjModel* model) {
    for (size_t i = 0; i < kJointCount; ++i) {
      std::string name(kJointNames[i]);
      int id = mj_name2id(model, mjOBJ_JOINT, name.c_str());
      if (id < 0 || model->jnt_qposadr[id] != int(7 + i) ||
          model->jnt_dofadr[id] != int(6 + i))
        throw std::runtime_error("joint order mismatch");
      limits[i] = model->jnt_user[id * model->nuser_jnt];
      if (limits[i] <= 0) throw std::runtime_error("missing effort limit");
      state.valid[i] = 1.;
      sense.emplace_back(name, "position", &state.position[i]);
      sense.emplace_back(name, "velocity", &state.velocity[i]);
      sense.emplace_back(name, "effort", &state.effort[i]);
      cmd.emplace_back(name, "position", &command.position[i]);
      cmd.emplace_back(name, "velocity", &command.velocity[i]);
      cmd.emplace_back(name, "effort", &command.effort[i]);
      cmd.emplace_back(name, "kp", &command.kp[i]);
      cmd.emplace_back(name, "kd", &command.kd[i]);
    }
    cmd.emplace_back("custom_dog", "simulation_motor_mode", &mode);
    std::vector<hardware_interface::LoanedCommandInterface> c;
    std::vector<hardware_interface::LoanedStateInterface> s;
    for (auto& item : cmd) c.emplace_back(item);
    for (auto& item : sense) s.emplace_back(item);
    controller.assign_interfaces(std::move(c), std::move(s));
  }

  void stage(int ms) {
    HybridJointCommand bounded{};
    if (mode != 2.) {
      packets.clear();
      active = {};
    }
    if (mode != 2. && mode != 1.) return;
    if (!BoundedMotorPdCommand(command, state, limits, bounded))
      throw std::runtime_error("invalid hybrid packet");
    if (mode == 1.)
      active = bounded;
    else
      packets.emplace_back(ms + 4 + delay_ms, bounded);
  }

  void apply(int ms, mjData* data) {
    while (!packets.empty() && packets.front().first <= ms) {
      active = packets.front().second;
      packets.pop_front();
    }
    for (size_t i = 0; i < kJointCount; ++i) {
      double v = state.velocity[i];
      double effort = EquivalentEffort(active, state, i);
      if (!std::isfinite(effort))
        throw std::runtime_error("nonfinite motor request");
      state.effort[i] = effort;
      if (mode == 2.) {
        const auto ratio = std::abs(effort) / limits[i];
        peak = std::max(peak, ratio);
        motion_peak.Observe(ms, i, ratio);
      }
      // Identical joint-side convention to Fortress. Preserve intersample
      // peaks.
      data->qfrc_applied[6 + i] =
          effort - coulomb[i] * std::tanh(v / .05) - viscous[i] * v;
    }
  }
};

geometry_msgs::msg::Quaternion rotation(const mjData* d) {
  geometry_msgs::msg::Quaternion q;
  q.w = d->qpos[3];
  q.x = d->qpos[4];
  q.y = d->qpos[5];
  q.z = d->qpos[6];
  return q;
}

void simulate(int argc, char** argv) {
  if ((argc != 28 && argc != 29) || !std::getenv("ROS_LOCALHOST_ONLY") ||
      std::string(std::getenv("ROS_LOCALHOST_ONLY")) != "1" ||
      !std::getenv("ROS_DOMAIN_ID"))
    throw std::runtime_error("use the simulation runner");
  int domain = std::stoi(std::getenv("ROS_DOMAIN_ID"));
  if (domain < 80 || domain > 120)
    throw std::runtime_error("unisolated domain");
  char error[1024]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  auto* m = model.get();
  if (!m || m->nq != 19 || m->nv != 18 || m->nuser_jnt != 1 ||
      m->nsensordata != 6 || m->opt.timestep != .001)
    throw std::runtime_error(std::string("bad model: ") + error);
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(m),
                                                         mj_deleteData);
  auto* d = data.get();
  Motors motor;
  // Optional paired gyro/accel + attitude residuals from
  // simulation_measurements.py.
  std::vector<std::array<double, 9>> noise;
  if (argc == 29) {
    std::ifstream input(argv[28], std::ios::binary | std::ios::ate);
    const auto bytes = static_cast<std::streamoff>(input.tellg());
    if (bytes <= 0 || bytes > 64000000 || bytes % (18 * sizeof(double)))
      throw std::runtime_error("invalid IMU replay size");
    noise.resize(bytes / (9 * sizeof(double)));
    input.seekg(0);
    if (!input.read(reinterpret_cast<char*>(noise.data()), bytes))
      throw std::runtime_error("truncated IMU replay");
  }
  motor.delay_ms = std::stoi(argv[3]);
  for (size_t i = 0; i < 12; i++) {
    motor.coulomb[i] = std::stod(argv[i + 4]);
    motor.viscous[i] = std::stod(argv[i + 16]);
    if (!std::isfinite(motor.coulomb[i]) || !std::isfinite(motor.viscous[i]) ||
        motor.coulomb[i] < 0 || motor.viscous[i] < 0 ||
        motor.delay_ms < 0 || motor.delay_ms > 50)
      throw std::runtime_error("invalid motor model");
  }
  pluginlib::ClassLoader<Controller> loader(
      "controller_interface", "controller_interface::ControllerInterface");
  auto ctrl =
      loader.createSharedInstance("custom_dog_control/NmpcWbcController");
  rclcpp::NodeOptions opts;
  opts.arguments({"--ros-args", "--params-file", argv[2]})
      .allow_undeclared_parameters(true)
      .automatically_declare_parameters_from_overrides(true);
  if (ctrl->init("nmpc_wbc_controller", "", opts) !=
      controller_interface::return_type::OK)
    throw std::runtime_error("controller init failed");
  auto node = ctrl->get_node();
  if (node->get_parameter("hardware_mode").as_string() != "fortress_hybrid" ||
      !node->get_parameter("use_sim_time").as_bool() ||
      node->get_parameter("use_sim_ground_truth").as_bool() ||
      node->get_parameter("motor_pd_budget_horizon_s").as_double() != 0. ||
      ctrl->configure().label() != "inactive")
    throw std::runtime_error("bad simulation config");
  auto pose = node->get_parameter("passive_joint_positions").as_double_array();
  std::copy_n(pose.begin(), 12, d->qpos + 7);
  mj_forward(m, d);
  motor.connect(*ctrl, m);
  auto sim = std::make_shared<rclcpp::Node>("dog_mujoco_plant");
  auto clock = sim->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
  auto imu = sim->create_publisher<sensor_msgs::msg::Imu>(
      "/imu", rclcpp::SensorDataQoS());
  auto odom = sim->create_publisher<nav_msgs::msg::Odometry>(
      "/ground_truth/odom", rclcpp::SensorDataQoS());
  auto joints = sim->create_publisher<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  if (node->activate().label() != "active")
    throw std::runtime_error("controller activation failed");
  sensor_msgs::msg::JointState js;
  for (const auto& name : kJointNames) js.name.emplace_back(name);
  // For paired validation leave the asynchronous SQP thread the same wall
  // budget as flat_fortress.sdf. Physics and controller dt stay unchanged.
  const auto* match = std::getenv("CUSTOM_DOG_MATCH_FORTRESS_CLOCK");
  const auto wall_step = match && std::string(match) == "1" ? 2ms : 1ms;
  auto next = Timer::now();
  double physics = 0, controller = 0;
  sensor_msgs::msg::Imu msg;
  for (int ms = 1; rclcpp::ok(); ++ms) {
    auto stamp = rclcpp::Time(int64_t(ms) * 1000000, RCL_ROS_TIME);
    std::copy_n(d->qpos + 7, 12, motor.state.position.begin());
    std::copy_n(d->qvel + 6, 12, motor.state.velocity.begin());
    if (ms % 4 == 0 || ms % 5 == 0) {
      rosgraph_msgs::msg::Clock tick;
      tick.clock = stamp;
      clock->publish(tick);
    }
    if (ms % 5 == 0 || (!noise.empty() && ms >= 5 && ms % 5 == 3)) {
      // mj_step leaves sensor channels at the previous integration state.
      // Refresh them at the joint/attitude sample without advancing time.
      auto sample_begin = Timer::now();
      mj_forward(m, d);
      physics += std::chrono::duration<double>(Timer::now() - sample_begin).count();
      std::array<double, 9> row{};
      if (!noise.empty()) row = noise[((ms - 5) * 2 / 5) % noise.size()];
      if (ms % 5 == 0) {
        msg.header.stamp = stamp;
        double q[4];
        std::copy_n(d->qpos + 3, 4, q);
        mju_quatIntegrate(q, row.data() + 6, 1.);
        msg.orientation.w = q[0];
        msg.orientation.x = q[1];
        msg.orientation.y = q[2];
        msg.orientation.z = q[3];
      }
      msg.angular_velocity.x = d->sensordata[0] + row[0];
      msg.angular_velocity.y = d->sensordata[1] + row[1];
      msg.angular_velocity.z = d->sensordata[2] + row[2];
      msg.linear_acceleration.x = d->sensordata[3] + row[3];
      msg.linear_acceleration.y = d->sensordata[4] + row[4];
      msg.linear_acceleration.z = d->sensordata[5] + row[5];
      imu->publish(msg);
    }
    if (ms % 4 == 0) {
      executor.spin_some();
      const auto begin = Timer::now();
      if (ctrl->update(stamp, rclcpp::Duration(0, 4000000)) !=
          controller_interface::return_type::OK)
        throw std::runtime_error("controller update failed");
      controller += std::chrono::duration<double>(Timer::now() - begin).count();
      motor.stage(ms);
      js.header.stamp = stamp;
      js.position.assign(d->qpos + 7, d->qpos + 19);
      joints->publish(js);
      nav_msgs::msg::Odometry msg;
      msg.header.stamp = stamp;
      msg.pose.pose.orientation = rotation(d);
      auto& pos = msg.pose.pose.position;
      pos.x = d->qpos[0];
      pos.y = d->qpos[1];
      pos.z = d->qpos[2];
      auto& v = msg.twist.twist.linear;
      v.x = d->qvel[0];
      v.y = d->qvel[1];
      v.z = d->qvel[2];
      odom->publish(msg);
    }
    motor.apply(ms, d);
    motor.motion_peak.Report(ms);
    auto begin = Timer::now();
    mj_step(m, d);
    physics += std::chrono::duration<double>(Timer::now() - begin).count();
    if (std::abs(d->time - ms * .001) > 1e-6)
      throw std::runtime_error("MuJoCo clock reset");
    if (ms % 1000 == 0)
      std::cout << "Motor physics cumulative stats: sim_time=" << ms * .001
                << " peak_ratio=" << motor.peak << " physics_s=" << physics
                << " update_s=" << controller << std::endl;
    // Never try to catch up an OS scheduling stall with a burst of
    // immediate observations. The SQP thread needs actual wall time.
    next = std::max(next + wall_step, Timer::now());
    std::this_thread::sleep_until(next);
  }
  std::cout << "Motor physics cumulative stats: sim_time=" << d->time
            << " peak_ratio=" << motor.peak << " physics_s=" << physics
            << " update_s=" << controller << std::endl;
  ctrl->release_interfaces();
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(0, nullptr);
  try {
    simulate(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "Simulation failed: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
