#include "blvr_diffbot_hardware/blvr_diffbot_system.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

#include <cmath>
#include <memory>
#include <utility>

#include "pluginlib/class_list_macros.hpp"

namespace blvr_diffbot_hardware
{

hardware_interface::CallbackReturn
BlvrDiffbotSystemHardware::on_init(const hardware_interface::HardwareInfo &info)
{
  RCLCPP_INFO(rclcpp::get_logger("BlvrDiffbotSystemHardware"), "Initializing hardware interface...");

  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    RCLCPP_ERROR(rclcpp::get_logger("BlvrDiffbotSystemHardware"), "Parent on_init failed");
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    hw_start_sec_       = std::stod(info_.hardware_parameters.at("example_param_hw_start_duration_sec"));
    hw_stop_sec_        = std::stod(info_.hardware_parameters.at("example_param_hw_stop_duration_sec"));
    device_name_        = info_.hardware_parameters.at("device_name");
    gear_ratio_         = std::stod(info_.hardware_parameters.at("gear_ratio"));
    encoder_resolution_ = std::stod(info_.hardware_parameters.at("encoder_resolution"));

    if (info_.hardware_parameters.count("share_global_id")) {
      share_global_id_ = static_cast<uint8_t>(std::stoi(info_.hardware_parameters.at("share_global_id")));
    }
    if (info_.hardware_parameters.count("poll_period_ms")) {
      poll_period_ = std::chrono::milliseconds(std::stoi(info_.hardware_parameters.at("poll_period_ms")));
    }
    if (info_.hardware_parameters.count("acc_rate")) {
      acc_rate_ = std::stoi(info_.hardware_parameters.at("acc_rate"));
    }
    if (info_.hardware_parameters.count("dec_rate")) {
      dec_rate_ = std::stoi(info_.hardware_parameters.at("dec_rate"));
    }
    if (info_.hardware_parameters.count("torque_limit")) {
      torque_limit_ = std::stoi(info_.hardware_parameters.at("torque_limit"));
    }
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("BlvrDiffbotSystemHardware"), "Parameter parse error: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  hw_positions_.assign(info_.joints.size(), 0.0);
  hw_velocities_.assign(info_.joints.size(), 0.0);
  hw_efforts_.assign(info_.joints.size(), 0.0);
  hw_commands_.assign(info_.joints.size(), 0.0);
  prev_step_.assign(info_.joints.size(), 0);

  serial_port_ = std::make_shared<BlvrComunicator>();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
BlvrDiffbotSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
    state_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_EFFORT,   &hw_efforts_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
BlvrDiffbotSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < info_.joints.size(); i++) {
    command_interfaces.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }
  return command_interfaces;
}

// ✅ Helper: STOP both motors using ID-share
void BlvrDiffbotSystemHardware::sendIdShareStop()
{
  if (!serial_port_) return;

  std::array<BlvrComunicator::IdShareCmd, 2> cmd{};

  // We send a trigger pulse: 1 then 0
  for (int pulse = 0; pulse < 2; ++pulse) {
    const int trig = (pulse == 0) ? 1 : 0;

    for (int i = 0; i < 2; ++i) {
      cmd[i].op_type_note45 = op_type_;      // 16 (speed control)
      cmd[i].vel_rpm_note47 = 0;             // STOP
      cmd[i].acc_note48     = acc_rate_;
      cmd[i].dec_note49     = dec_rate_;
      cmd[i].torque_note50  = torque_limit_;
      cmd[i].trigger_note51 = trig;
    }

    std::array<BlvrComunicator::IdShareFb, 2> fb{};
    (void)serial_port_->idshareCycle(share_global_id_, cmd, &fb);

    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  // Also reset mailbox
  {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    pending_rpm_[0] = 0;
    pending_rpm_[1] = 0;
  }
  last_sent_rpm_ = {0, 0};
}

hardware_interface::CallbackReturn
BlvrDiffbotSystemHardware::on_activate(const rclcpp_lifecycle::State &)
{
  rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(hw_start_sec_)));

  for (size_t i = 0; i < hw_positions_.size(); i++) {
    hw_positions_[i]  = 0.0;
    hw_velocities_[i] = 0.0;
    hw_commands_[i]   = 0.0;
    prev_step_[i]     = 0;
  }

  {
    std::lock_guard<std::mutex> lk(cache_mtx_);
    cached_[0] = CachedMotorState{};
    cached_[1] = CachedMotorState{};
  }
  {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    pending_rpm_[0].reset();
    pending_rpm_[1].reset();
    last_sent_rpm_ = {0, 0};
  }
  trigger_high_next_ = false;

  if (serial_port_->openDevice(device_name_, 230400, 'E', 8, 1) != BlvrComunicator::return_type::SUCCESS) {
    RCLCPP_FATAL(rclcpp::get_logger("BlvrDiffbotSystemHardware"),
                 "Failed to open device %s.", device_name_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // ---- Excite both motors (unicast) ----
  constexpr int kExciteRetries = 5;
  constexpr std::chrono::milliseconds kBaseBackoff{50};
  constexpr std::chrono::milliseconds kMaxBackoff{200};

  auto try_excite = [&](int motor_id) -> bool {
    std::chrono::milliseconds backoff = kBaseBackoff;
    for (int attempt = 1; attempt <= kExciteRetries; ++attempt) {
      const int rc = serial_port_->setExcitation(motor_id);
      if (rc >= 0) {
        RCLCPP_INFO(rclcpp::get_logger("BlvrDiffbotSystemHardware"),
                    "Motor %d excited (attempt %d, rc=%d).", motor_id, attempt, rc);
        return true;
      }
      RCLCPP_WARN(rclcpp::get_logger("BlvrDiffbotSystemHardware"),
                  "Excitation failed for motor %d (attempt %d/%d, rc=%d).",
                  motor_id, attempt, kExciteRetries, rc);

      if (attempt < kExciteRetries) {
        rclcpp::sleep_for(backoff);
        backoff = std::min(backoff * 2, kMaxBackoff);
      }
    }
    return false;
  };

  bool excite_ok = true;
  for (int motor_id = 1; motor_id <= 2; ++motor_id) {
    if (!try_excite(motor_id)) excite_ok = false;
  }
  if (!excite_ok) {
    serial_port_->closeDevice();
    return hardware_interface::CallbackReturn::ERROR;
  }

  // ✅ Safety: ensure both motors are at STOP state before running loop
  sendIdShareStop();

  io_running_.store(true);
  io_thread_ = std::thread([this]() { this->ioLoop(); });

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn
BlvrDiffbotSystemHardware::on_deactivate(const rclcpp_lifecycle::State &)
{
  // 1) Stop IO thread first
  io_running_.store(false);
  if (io_thread_.joinable()) io_thread_.join();

  if (serial_port_) {
    // 2) STOP both motors together via ID-share (global id 15)
    sendIdShareStop();

    // 3) De-excite motors (unicast)
    // Retry a little because sometimes servo-off can be missed if bus is noisy
    for (int motor_id = 1; motor_id <= 2; ++motor_id) {
      for (int attempt = 0; attempt < 3; ++attempt) {
        if (serial_port_->clearExcitation(motor_id) >= 0) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }

    // 4) Close port
    serial_port_->closeDevice();
  }

  rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(hw_stop_sec_)));

  return hardware_interface::CallbackReturn::SUCCESS;
}

void BlvrDiffbotSystemHardware::ioLoop()
{
  while (io_running_.load()) {
    const auto loop_start = std::chrono::steady_clock::now();

    // 1) Fetch mailbox RPMs
    std::array<int, 2> rpm_cmd = last_sent_rpm_;
    bool any_changed = false;

    {
      std::lock_guard<std::mutex> lk(cmd_mtx_);
      for (int i = 0; i < 2; ++i) {
        if (pending_rpm_[i].has_value()) {
          rpm_cmd[i] = pending_rpm_[i].value();
          pending_rpm_[i].reset();
        }
        if (rpm_cmd[i] != last_sent_rpm_[i]) any_changed = true;
      }
    }

    // 2) Trigger pulse if changed (1 then next loop 0)
    int trig = 0;
    if (any_changed) {
      trig = 1;
      trigger_high_next_ = true;
    } else if (trigger_high_next_) {
      trig = 0;
      trigger_high_next_ = false;
    }

    // 3) Build ID-share cmd
    std::array<BlvrComunicator::IdShareCmd, 2> cmd{};
    for (int i = 0; i < 2; ++i) {
      cmd[i].op_type_note45 = op_type_;
      cmd[i].vel_rpm_note47 = rpm_cmd[i];
      cmd[i].acc_note48     = acc_rate_;
      cmd[i].dec_note49     = dec_rate_;
      cmd[i].torque_note50  = torque_limit_;
      cmd[i].trigger_note51 = trig;
    }

    // 4) One FC17 cycle
    std::array<BlvrComunicator::IdShareFb, 2> fb{};
    const int rc = serial_port_->idshareCycle(share_global_id_, cmd, &fb);

    if (rc == 0) {
      {
        std::lock_guard<std::mutex> lk(cache_mtx_);
        for (int i = 0; i < 2; ++i) {
          cached_[i].step   = fb[i].step_note102;
          cached_[i].rpm    = fb[i].rpm_note103;
          cached_[i].torque = fb[i].torque_note107;
          cached_[i].stamp  = rclcpp::Clock().now();
          cached_[i].valid  = fb[i].valid;
        }
      }
      last_sent_rpm_ = rpm_cmd;
    } else {
      std::lock_guard<std::mutex> lk(cache_mtx_);
      cached_[0].valid = false;
      cached_[1].valid = false;
    }
    
    const auto elapsed = std::chrono::steady_clock::now() - loop_start;
    if (elapsed < poll_period_) {
      std::this_thread::sleep_for(poll_period_ - elapsed);
    }
  }
}

hardware_interface::return_type
BlvrDiffbotSystemHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::array<CachedMotorState, 2> snap;
  {
    std::lock_guard<std::mutex> lk(cache_mtx_);
    snap = cached_;
  }

  for (size_t i = 0; i < hw_commands_.size(); i++) {
    const int motor_direction = (i % 2 == 0) ? 1 : -1;

    const int step   = snap[i].valid ? snap[i].step   : prev_step_[i];
    const int rpm    = snap[i].valid ? snap[i].rpm    : 0;
    const int torque = snap[i].valid ? snap[i].torque : 0;

    const int diff_step = step - prev_step_[i];
    prev_step_[i] = step;

    hw_positions_[i] += static_cast<double>(motor_direction * diff_step)
                        * 2.0 * M_PI / (gear_ratio_ * encoder_resolution_);

    hw_velocities_[i] = static_cast<double>(motor_direction * rpm)
                        * 2.0 * M_PI / (gear_ratio_ * 60.0);

    hw_efforts_[i] = static_cast<double>(motor_direction * torque)
                     / 1000.0 * BLVR_RATED_TORQUE * gear_ratio_;
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type
BlvrDiffbotSystemHardware::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::array<int, 2> rpm_cmds{0, 0};

  for (size_t i = 0; i < hw_commands_.size(); ++i) {
    const int motor_direction = (i % 2 == 0) ? 1 : -1;

    double motor_rpm_d = motor_direction *
      (hw_commands_[i] * 60.0 * gear_ratio_ / (2.0 * M_PI));

    const int MAX_ABS_RPM = 3000;
    int rpm = static_cast<int>(std::llround(motor_rpm_d));
    if (rpm >  MAX_ABS_RPM) rpm =  MAX_ABS_RPM;
    if (rpm < -MAX_ABS_RPM) rpm = -MAX_ABS_RPM;

    rpm_cmds[i] = rpm;
  }

  {
    std::lock_guard<std::mutex> lk(cmd_mtx_);
    for (int i = 0; i < 2; ++i) {
      pending_rpm_[i] = rpm_cmds[i];
    }
  }

  return hardware_interface::return_type::OK;
}

} // namespace blvr_diffbot_hardware

PLUGINLIB_EXPORT_CLASS(blvr_diffbot_hardware::BlvrDiffbotSystemHardware,
                       hardware_interface::SystemInterface)
