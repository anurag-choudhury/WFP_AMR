#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include "blvr_diffbot_hardware/blvr_comunicator.h"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace blvr_diffbot_hardware
{

// Put your real rated torque constant here (from your previous project)
static constexpr double BLVR_RATED_TORQUE = 1.0;

struct CachedMotorState
{
  int step{0};
  int rpm{0};
  int torque{0};
  rclcpp::Time stamp{};
  bool valid{false};
};

class BlvrDiffbotSystemHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(BlvrDiffbotSystemHardware)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  void ioLoop();

  // ✅ This is the “helper” you asked about:
  // It sends a STOP to BOTH motors using ID-share (vel=0 + trigger pulse)
  void sendIdShareStop();

  // hw params
  double hw_start_sec_{0.0};
  double hw_stop_sec_{0.0};
  std::string device_name_;
  double gear_ratio_{1.0};
  double encoder_resolution_{1.0};

  // joint state/command buffers
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_efforts_;
  std::vector<double> hw_commands_;
  std::vector<int> prev_step_;

  // modbus
  std::shared_ptr<BlvrComunicator> serial_port_;

  // IO thread
  std::atomic<bool> io_running_{false};
  std::thread io_thread_;

  // ID share config
  uint8_t share_global_id_{15};
  std::chrono::milliseconds poll_period_{10};

  // cache
  std::mutex cache_mtx_;
  std::array<CachedMotorState, 2> cached_{};

  // command mailbox
  std::mutex cmd_mtx_;
  std::array<std::optional<int>, 2> pending_rpm_{};
  std::array<int, 2> last_sent_rpm_{0, 0};

  // trigger pulse state for runtime loop
  bool trigger_high_next_{false};

  // command constants
  int op_type_{16};       // speed control
  int acc_rate_{600};
  int dec_rate_{500};
  int torque_limit_{800};
};

} // namespace blvr_diffbot_hardware
