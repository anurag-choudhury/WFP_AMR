#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include <modbus/modbus.h>

namespace blvr_diffbot_hardware
{

class BlvrComunicator
{
public:
  enum class return_type { SUCCESS = 0, ERROR = 1 };

  BlvrComunicator();
  ~BlvrComunicator();

  return_type openDevice(const std::string &device, int baud, char parity, int data_bit, int stop_bit);
  void closeDevice();

  // ---- Excitation control (unicast) ----
  int setExcitation(int motor_id);     // ON  (0x007C = 1)
  int clearExcitation(int motor_id);   // OFF (0x007C = 0)

  // ---- Unicast read helpers (kept for debug / fallback) ----
  int readStep(int motor_id, int *step);
  int readRpm(int motor_id, int *rpm);
  int readTorque(int motor_id, int *torque);
  int readStepRpmTorque(int motor_id, int *step, int *rpm, int *torque);

  // ---- Unicast write helper (kept for debug / fallback) ----
  int writeSpeedCommand(int motor_id, int rpm);

  // Legacy helpers (not needed in ID-share runtime)
  int broadcastTrigger(int start_reg, int pulse_us);
  int immediateStop();

  int readRegister(int motor_id, int addr, int *value);
  int writeRegister(int motor_id, int addr, int value);
  int writeSingleRegister(int motor_id, int addr, int value);

  // ---- ID Share mode structs ----
  struct IdShareCmd
  {
    int32_t op_type_note45;   // Write data 0  (NET-ID 45)  e.g. 16 speed control
    int32_t vel_rpm_note47;   // Write data 1  (NET-ID 47)  signed rpm
    int32_t acc_note48;       // Write data 2  (NET-ID 48)
    int32_t dec_note49;       // Write data 3  (NET-ID 49)
    int32_t torque_note50;    // Write data 4  (NET-ID 50)
    int32_t trigger_note51;   // Write data 5  (NET-ID 51)  pulse 0/1
  };

  struct IdShareFb
  {
    int32_t step_note102;     // Read data 0 (NET-ID 102)
    int32_t rpm_note103;      // Read data 1 (NET-ID 103)
    int32_t torque_note107;   // Read data 2 (NET-ID 107)
    bool valid{false};
  };

  // One FC17 cycle to Global ID (15)
  // Assumes:
  //   Share No = 2
  //   Read 0..2 = 102,103,107  => 14 read regs total
  //   Write 0..5 = 45,47,48,49,50,51 => 24 write regs total
  int idshareCycle(uint8_t global_id,
                   const std::array<IdShareCmd, 2> &cmd,
                   std::array<IdShareFb, 2> *fb);

private:
  modbus_t *ctx_;
};

} // namespace blvr_diffbot_hardware
