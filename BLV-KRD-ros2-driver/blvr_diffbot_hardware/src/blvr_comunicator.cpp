#include "blvr_diffbot_hardware/blvr_comunicator.h"

#include <algorithm>
#include <cerrno>
#include <iostream>
#include <unistd.h>

namespace blvr_diffbot_hardware
{

static std::mutex modbus_mutex_;
static int last_slave_id = -1;

// ---- 32-bit pack/unpack (MSW first) ----
static inline void pack32_msw_first(int32_t v, uint16_t &msw, uint16_t &lsw)
{
  uint32_t u = static_cast<uint32_t>(v);
  msw = static_cast<uint16_t>((u >> 16) & 0xFFFF);
  lsw = static_cast<uint16_t>(u & 0xFFFF);
}

static inline int32_t unpack32_msw_first(uint16_t msw, uint16_t lsw)
{
  uint32_t u = (static_cast<uint32_t>(msw) << 16) | static_cast<uint32_t>(lsw);
  return static_cast<int32_t>(u);
}

BlvrComunicator::BlvrComunicator() : ctx_(nullptr) {}

BlvrComunicator::~BlvrComunicator()
{
  closeDevice();
}

BlvrComunicator::return_type BlvrComunicator::openDevice(
    const std::string &device, int baud, char parity, int data_bit, int stop_bit)
{
  std::lock_guard<std::mutex> lock(modbus_mutex_);

  ctx_ = modbus_new_rtu(device.c_str(), baud, parity, data_bit, stop_bit);
  if (!ctx_) {
    std::cerr << "Unable to allocate libmodbus context\n";
    return return_type::ERROR;
  }

  // Tight timeouts (tune if needed)
  modbus_set_response_timeout(ctx_, 0, 120000); // 20ms
  modbus_set_byte_timeout(ctx_, 0, 3000);      // 2ms/byte

  if (modbus_connect(ctx_) == -1) {
    std::cerr << "Connection failed: " << modbus_strerror(errno) << "\n";
    modbus_free(ctx_);
    ctx_ = nullptr;
    return return_type::ERROR;
  }

  last_slave_id = -1;
  return return_type::SUCCESS;
}

void BlvrComunicator::closeDevice()
{
  std::lock_guard<std::mutex> lock(modbus_mutex_);
  if (ctx_) {
    modbus_close(ctx_);
    modbus_free(ctx_);
    ctx_ = nullptr;
    last_slave_id = -1;
  }
}

// ---- Excitation ON/OFF (unicast) ----
int BlvrComunicator::setExcitation(int motor_id)
{
  // Drive-specific: 0x007C = 1 (32-bit)
  usleep(2000);
  return writeRegister(motor_id, 0x007C, 1);
}

int BlvrComunicator::clearExcitation(int motor_id)
{
  // Drive-specific: 0x007C = 0 (32-bit)
  usleep(2000);
  return writeRegister(motor_id, 0x007C, 0);
}

int BlvrComunicator::readStep(int motor_id, int *step)      { return readRegister(motor_id, 0x00CC, step); }
int BlvrComunicator::readRpm(int motor_id, int *rpm)        { return readRegister(motor_id, 0x00CE, rpm); }
int BlvrComunicator::readTorque(int motor_id, int *torque)  { return readRegister(motor_id, 0x00D6, torque); }

int BlvrComunicator::readStepRpmTorque(int motor_id, int *step, int *rpm, int *torque)
{
  if (!ctx_) return -1;
  std::lock_guard<std::mutex> lock(modbus_mutex_);

  if (last_slave_id != motor_id) {
    if (modbus_set_slave(ctx_, motor_id) == -1) return -1;
    last_slave_id = motor_id;
  }

  constexpr int start = 0x00CC;
  constexpr int count = 12;
  uint16_t reg[count] = {0};

  int rc = modbus_read_registers(ctx_, start, count, reg);
  if (rc != count) return -1;

  *step   = unpack32_msw_first(reg[0],  reg[1]);
  *rpm    = unpack32_msw_first(reg[2],  reg[3]);
  *torque = unpack32_msw_first(reg[10], reg[11]);

  return 0;
}

int BlvrComunicator::writeSpeedCommand(int motor_id, int rpm)
{
  if (!ctx_) return -1;
  std::lock_guard<std::mutex> lock(modbus_mutex_);

  if (last_slave_id != motor_id) {
    if (modbus_set_slave(ctx_, motor_id) == -1) return -1;
    last_slave_id = motor_id;
  }

  const int mode     = 16;
  const int position = 0;
  const int acc_rate = 450;
  const int dec_rate = 220;
  const int torque   = 5000;

  auto write32 = [&](int start_reg, int32_t value) -> bool {
    uint16_t regs[2];
    uint16_t msw, lsw;
    pack32_msw_first(value, msw, lsw);
    regs[0] = msw;
    regs[1] = lsw;
    return modbus_write_registers(ctx_, start_reg, 2, regs) == 2;
  };

  bool ok =
      write32(90,  mode)     &&
      write32(92,  position) &&
      write32(94,  rpm)      &&
      write32(96,  acc_rate) &&
      write32(98,  dec_rate) &&
      write32(100, torque);

  return ok ? 0 : -1;
}

int BlvrComunicator::readRegister(int motor_id, int addr, int *value)
{
  if (!ctx_) return -1;
  std::lock_guard<std::mutex> lock(modbus_mutex_);

  if (last_slave_id != motor_id) {
    if (modbus_set_slave(ctx_, motor_id) == -1) return -1;
    last_slave_id = motor_id;
  }

  uint16_t data[2] = {0, 0};
  int rc = modbus_read_registers(ctx_, addr, 2, data);
  if (rc != 2) return -1;

  *value = unpack32_msw_first(data[0], data[1]);
  return 0;
}

int BlvrComunicator::writeRegister(int motor_id, int addr, int value)
{
  if (!ctx_) return -1;
  std::lock_guard<std::mutex> lock(modbus_mutex_);

  if (last_slave_id != motor_id) {
    if (modbus_set_slave(ctx_, motor_id) == -1) return -1;
    last_slave_id = motor_id;
  }

  uint16_t data[2];
  uint16_t msw, lsw;
  pack32_msw_first(static_cast<int32_t>(value), msw, lsw);
  data[0] = msw;
  data[1] = lsw;

  int rc = modbus_write_registers(ctx_, addr, 2, data);
  return (rc == 2) ? rc : -1;
}

int BlvrComunicator::writeSingleRegister(int motor_id, int addr, int value)
{
  if (!ctx_) return -1;
  std::lock_guard<std::mutex> lock(modbus_mutex_);

  if (last_slave_id != motor_id) {
    if (modbus_set_slave(ctx_, motor_id) == -1) return -1;
    last_slave_id = motor_id;
  }

  return modbus_write_register(ctx_, addr, static_cast<uint16_t>(value));
}

// Legacy (kept)
int BlvrComunicator::broadcastTrigger(int start_reg, int pulse_us)
{
  if (!ctx_) return -1;
  if (pulse_us < 1000) pulse_us = 1000;

  std::lock_guard<std::mutex> lock(modbus_mutex_);

  if (modbus_set_slave(ctx_, 0) == -1) return -1;

  uint16_t regs_on[2] = {0x0000, 0x0001};
  if (modbus_write_registers(ctx_, start_reg, 2, regs_on) != 2) return -1;

  last_slave_id = -1;
  return 0;
}

int BlvrComunicator::immediateStop()
{
  if (!ctx_) return -1;
  std::lock_guard<std::mutex> lock(modbus_mutex_);

  modbus_set_slave(ctx_, 0);

  uint16_t regs_mode[2] = {0x0000, 32};
  modbus_write_registers(ctx_, 90, 2, regs_mode);

  uint16_t regs_on[2]  = {0x0000, 0x0001};
  uint16_t regs_off[2] = {0x0000, 0x0000};

  modbus_write_registers(ctx_, 102, 2, regs_on);
  usleep(10000);
  modbus_write_registers(ctx_, 102, 2, regs_off);

  last_slave_id = -1;
  std::cerr << "[BlvrComunicator] Immediate STOP broadcast issued\n";
  return 0;
}

// ------------------------------------------------------------
// ID SHARE MODE: ONE FC17 cycle to Global ID
// Your mapping:
//   Write0..5 = 45,47,48,49,50,51  => 6 items => 12 regs per axis => 24 total
//   Read0..2  = 102,103,107        => 3 items => 6 regs per axis
//   Total read regs = (6 + 1) * 2 = 14 (includes check register)
// ------------------------------------------------------------
int BlvrComunicator::idshareCycle(uint8_t global_id,
                                 const std::array<IdShareCmd, 2> &cmd,
                                 std::array<IdShareFb, 2> *fb)
{
  if (!ctx_ || !fb) return -1;
  std::lock_guard<std::mutex> lock(modbus_mutex_);

  if (modbus_set_slave(ctx_, global_id) == -1) return -1;

  constexpr int WRITE_ADDR = 0x0000;
  constexpr int WRITE_NB   = 24;

  constexpr int READ_ADDR  = 0x0000;
  constexpr int READ_NB    = 14;

  uint16_t w[WRITE_NB] = {0};
  uint16_t r[READ_NB]  = {0};

  auto put_slot = [&](int axis, int slot, int32_t value) {
    // axis0 => 0..11, axis1 => 12..23
    const int base = axis * 12 + slot * 2;
    uint16_t msw, lsw;
    pack32_msw_first(value, msw, lsw);
    w[base + 0] = msw;
    w[base + 1] = lsw;
  };

  for (int a = 0; a < 2; ++a) {
    put_slot(a, 0, cmd[a].op_type_note45);
    put_slot(a, 1, cmd[a].vel_rpm_note47);
    put_slot(a, 2, cmd[a].acc_note48);
    put_slot(a, 3, cmd[a].dec_note49);
    put_slot(a, 4, cmd[a].torque_note50);
    put_slot(a, 5, cmd[a].trigger_note51);
  }

  // FC17: write then read
  const int rc = modbus_write_and_read_registers(ctx_,
                                                WRITE_ADDR, WRITE_NB, w,
                                                READ_ADDR,  READ_NB,  r);
  if (rc != READ_NB) {
    (*fb)[0].valid = false;
    (*fb)[1].valid = false;
    return -1;
  }

  auto parse_axis = [&](int axis, int off) {
    IdShareFb out;
    out.step_note102   = unpack32_msw_first(r[off + 0], r[off + 1]);
    out.rpm_note103    = unpack32_msw_first(r[off + 2], r[off + 3]);
    out.torque_note107 = unpack32_msw_first(r[off + 4], r[off + 5]);
    out.valid = true;
    (*fb)[axis] = out;
  };

  // Layout:
  // axis0: r[0..5], check r[6]
  // axis1: r[7..12], check r[13]
  parse_axis(0, 0);
  parse_axis(1, 7);

  last_slave_id = -1;
  return 0;
}

} // namespace blvr_diffbot_hardware
