/*
 * Snapmaker2-Controller Firmware
 * Copyright (C) 2019-2020 Snapmaker [https://github.com/Snapmaker]
 *
 * This file is part of Snapmaker2-Controller
 * (see https://github.com/Snapmaker/Snapmaker2-Controller)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "toolhead_dualextruder_b.h"

#include "../common/config.h"
#include "../common/debug.h"

// marlin headers
#include "src/Marlin.h"
#include "src/inc/MarlinConfig.h"
#include "src/module/temperature.h"
#include "src/module/stepper.h"
#include "src/module/planner.h"
#include "src/module/motion.h"
#include "src/module/tool_change.h"
#include "src/gcode/parser.h"
#include "src/feature/bedlevel/bedlevel.h"
#include "../service/system.h"
#include "../service/bed_level.h"
#include "../service/safety.h"
#include "toolhead_dualextruder.h"
#include "src/module/stepper_indirection.h"
#include "../snapmaker.h"
#include HAL_PATH(src/HAL, HAL.h)
#include "src/HAL/shared/persistent_store_api.h"

ToolHeadDualExtruderB dual_extruder_b(MODULE_DEVICE_ID_DUAL_EXTRUDER);

static void CallbackTemperatureB(CanStdDataFrame_t &cmd) {
  if (cmd.id.bits.length >= 8) dual_extruder_b.OnTemperature(cmd.data);
}
static void CallbackHotendTypeB(CanStdDataFrame_t &cmd) {
  if (cmd.id.bits.length >= 2) dual_extruder_b.OnHotendType(cmd.data);
}
static void CallbackFilamentB(CanStdDataFrame_t &cmd) {
  if (cmd.id.bits.length >= 2) dual_extruder_b.OnFilament(cmd.data);
}
static void CallbackHotendOffsetB(CanStdDataFrame_t &cmd) {
  if (cmd.id.bits.length >= 5) dual_extruder_b.OnHotendOffset(cmd.data);
}
static void CallbackExtruderInfoB(CanStdDataFrame_t &cmd) {
  if (cmd.id.bits.length >= 1) dual_extruder_b.OnExtruderInfo(cmd.data);
}
static void CallbackProbeB(CanStdDataFrame_t &cmd) {
  if (cmd.id.bits.length >= 3) dual_extruder_b.OnProbe(cmd.data);
}


uint8_t ToolHeadDualExtruderB::port_a_ = PORT_8PIN_1;

uint8_t ToolHeadDualExtruderB::heads_found_ = 0;
bool    ToolHeadDualExtruderB::head_b_present_ = false;

// result of the port search for M3100: DIR level seen by the head
// index: [head][port][ENABLE low/high][DIR driven low/high], -1 no answer, -2 not tested
static struct {
  uint32_t id;
  bool     assumed;
  int8_t   seen[PORT_8PIN_INVALID][2][2];
} probe_log[2];


int8_t ToolHeadDualExtruderB::ReadDir(MAC_t &mac, uint8_t dir_pin, uint8_t level) {
  CanExtCmd_t cmd;
  uint8_t     buffer[16];

  WRITE(dir_pin, level);
  vTaskDelay(pdMS_TO_TICKS(20));

  cmd.mac    = mac;
  cmd.data   = buffer;
  cmd.length = 2;
  cmd.data[MODULE_EXT_CMD_INDEX_ID]   = MODULE_EXT_CMD_CONFIG_REQ;
  cmd.data[MODULE_EXT_CMD_INDEX_DATA] = 0;
  if (canhost.SendExtCmdSync(cmd, 500) != E_SUCCESS)
    return -1;
  return cmd.data[MODULE_EXT_CMD_INDEX_DATA] ? 1 : 0;
}


// The module only reports the level of its DIR line. An open line can read HIGH by
// chance, so it has to follow LOW and HIGH before a port is accepted. This is tried
// with both ENABLE levels, the head might gate its inputs with it.
uint8_t ToolHeadDualExtruderB::FindPort(MAC_t &mac) {
  const uint8_t  pins[][STEPPER_PIN_COUNT] = PORT_TO_STEP_PIN;
  const uint8_t  e_port = axis_to_port[E_AXIS];
  const uint32_t id     = mac.val & MODULE_MAC_ID_MASK;

  const uint8_t slot = (probe_log[0].id == 0 || probe_log[0].id == id) ? 0 : 1;
  probe_log[slot].id      = id;
  probe_log[slot].assumed = false;
  memset(probe_log[slot].seen, -2, sizeof(probe_log[slot].seen));

  // n = -1: the port of the E axis first, then the ports no linear axis uses
  for (int n = -1; n < PORT_8PIN_INVALID; n++) {
    const uint8_t port = n < 0 ? e_port : (uint8_t)n;
    if (port >= PORT_8PIN_INVALID || (n >= 0 && port == e_port))
      continue;
    if (port == axis_to_port[X_AXIS] || port == axis_to_port[Y_AXIS] || port == axis_to_port[Z_AXIS])
      continue;

    const uint8_t *p = pins[port];
    // SET_OUTPUT also drives LOW, ENABLE of a dual extruder is active HIGH
    SET_OUTPUT(p[STEPPER_ENABLE]);
    SET_OUTPUT(p[STEPPER_STEP]);
    SET_OUTPUT(p[STEPPER_DIR]);

    bool found = false;
    for (uint8_t en = 0; en < 2 && !found; en++) {
      WRITE(p[STEPPER_ENABLE], en);
      int8_t *seen = probe_log[slot].seen[port][en];
      seen[0] = ReadDir(mac, p[STEPPER_DIR], LOW);
      seen[1] = ReadDir(mac, p[STEPPER_DIR], HIGH);
      found = (seen[0] == 0 && seen[1] == 1);
    }
    WRITE(p[STEPPER_DIR], LOW);
    WRITE(p[STEPPER_ENABLE], LOW);

    if (found)
      return port;
  }
  return PORT_8PIN_INVALID;
}


uint8_t ToolHeadDualExtruderB::FindPortOrAssume(MAC_t &mac, uint8_t assumed) {
  uint8_t port = FindPort(mac);
  if (port != PORT_8PIN_INVALID || assumed >= PORT_8PIN_INVALID)
    return port;

  // never take a port that belongs to a linear axis
  if (assumed == axis_to_port[X_AXIS] || assumed == axis_to_port[Y_AXIS] || assumed == axis_to_port[Z_AXIS])
    return PORT_8PIN_INVALID;

  const uint32_t id = mac.val & MODULE_MAC_ID_MASK;
  probe_log[probe_log[0].id == id ? 0 : 1].assumed = true;
  return assumed;
}


uint8_t ToolHeadDualExtruderB::AssumedPortA(MAC_t &mac) {
  // a single head: only the known one is expected on add-on 1
  if (heads_found_ < 2)
    return IsHeadB(mac.val) ? DUAL_ASSUMED_PORT : axis_to_port[E_AXIS];
  // two heads: only if we know which one is which
  if (heads_found_ == 2 && head_b_present_ && !IsHeadB(mac.val))
    return axis_to_port[E_AXIS];
  return PORT_8PIN_INVALID;
}


void ToolHeadDualExtruderB::ReportProbe() {
  for (uint8_t i = 0; i < 2; i++) {
    if (!probe_log[i].id)
      continue;
    SERIAL_ECHOPAIR("probe id ", (unsigned long)probe_log[i].id);
    SERIAL_ECHOLNPAIR(" assumed ", (int)probe_log[i].assumed);
    for (uint8_t port = 0; port < PORT_8PIN_INVALID; port++) {
      const int8_t (*seen)[2] = probe_log[i].seen[port];
      if (seen[0][0] == -2)
        continue;
      SERIAL_ECHOPAIR(" port ", (int)port + 1);
      SERIAL_ECHOPAIR(" EN0: ", (int)seen[0][0]);
      SERIAL_ECHOPAIR(" ", (int)seen[0][1]);
      SERIAL_ECHOPAIR(" EN1: ", (int)seen[1][0]);
      SERIAL_ECHOLNPAIR(" ", (int)seen[1][1]);
    }
  }
}


bool ToolHeadDualExtruderB::IsAddonPort(uint8_t port) {
  return port != PORT_8PIN_1;
}


void ToolHeadDualExtruderB::SetEPins(uint8_t port) {
  const uint8_t pins[][STEPPER_PIN_COUNT] = PORT_TO_STEP_PIN;
  if (port >= PORT_8PIN_INVALID)
    return;
  e0_step_pin   = pins[port][STEPPER_STEP];
  e0_dir_pin    = pins[port][STEPPER_DIR];
  e0_enable_pin = pins[port][STEPPER_ENABLE];
}


void ToolHeadDualExtruderB::SetPortA(uint8_t port) {
  port_a_ = port;
  SetEPins(port);
}


ErrCode ToolHeadDualExtruderB::Init(MAC_t &mac, uint8_t mac_index) {
  CanExtCmd_t  cmd;
  uint8_t      func_buffer[2 * 50 + 2];
  message_id_t message_id[50];
  Function_t   function;
  ErrCode      ret;

  if (IsOnline()) {
    LOG_E("more than two dual extruders!\n");
    return E_SAME_STATE;
  }

  // head A is known at this point, add-on 1 is left for head B
  port_ = FindPortOrAssume(mac, port_a_ != DUAL_ASSUMED_PORT ? DUAL_ASSUMED_PORT : PORT_8PIN_INVALID);
  if (port_ == PORT_8PIN_INVALID) {
    LOG_E("head B: no 8 pin port found\n");
    return E_INVALID_STATE;
  }

  cmd.mac    = mac;
  cmd.data   = func_buffer;
  cmd.length = 1;
  cmd.data[MODULE_EXT_CMD_INDEX_ID] = MODULE_EXT_CMD_GET_FUNCID_REQ;
  if (canhost.SendExtCmdSync(cmd, 500, 2) != E_SUCCESS)
    return E_FAILURE;

  if (cmd.data[MODULE_EXT_CMD_INDEX_DATA] > 50)
    return E_FAILURE;

  function.channel   = mac.bits.channel;
  function.mac_index = mac_index;
  function.sub_index = DUAL_B_SUB_INDEX;
  function.priority  = MODULE_FUNC_PRIORITY_DEFAULT;

  for (int i = 0; i < cmd.data[MODULE_EXT_CMD_INDEX_DATA]; i++) {
    CanStdCmdCallback_t cb = NULL;
    function.id = (cmd.data[i * 2 + 2] << 8 | cmd.data[i * 2 + 3]);
    switch (function.id) {
      case MODULE_FUNC_GET_NOZZLE_TEMP:      cb = CallbackTemperatureB; break;
      case MODULE_FUNC_REPORT_NOZZLE_TYPE:   cb = CallbackHotendTypeB;  break;
      case MODULE_FUNC_RUNOUT_SENSOR_STATE:  cb = CallbackFilamentB;    break;
      case MODULE_FUNC_PROBE_STATE:          cb = CallbackProbeB;       break;
      case MODULE_FUNC_REPORT_HOTEND_OFFSET: cb = CallbackHotendOffsetB; break;
      case MODULE_REPORT_EXTRUDER_INFO:      cb = CallbackExtruderInfoB; break;
      default: break;
    }
    message_id[i] = canhost.RegisterFunction(function, cb);
    if (message_id[i] == MODULE_MESSAGE_ID_INVALID) {
      LOG_E("head B: out of CAN message ids\n");
      return E_NO_RESRC;
    }
  }

  ret = canhost.BindMessageID(cmd, message_id);
  if (ret != E_SUCCESS)
    return ret;

  mac_index_ = mac_index;
  LoadLiveZ();
  LoadOffset();
  // after power on the left E driver of every dual extruder is enabled
  motor_off_pending_ = true;
  LOG_I("\tdual extruder B ready\n");
  return E_SUCCESS;
}


// module was power cycled and got its message ids again
void ToolHeadDualExtruderB::OnRebind(uint8_t mac_index) {
  if (!IsOnline() || mac_index != mac_index_)
    return;
  target_[0] = target_[1] = 0;
  fan_speed_ = 0;
  part_fan_[0] = part_fan_[1] = 0;
  safety.ForgetNozzleState(1);
  homed_ = false;
  patched_ = false;
  motor_off_pending_ = true;
  // the selected tool lost its state while printing
  if (active_ && systemservice.GetCurrentStatus() != SYSTAT_IDLE)
    systemservice.ThrowException(EHOST_EXECUTOR, ETYPE_LOST_HOST);
}


// only with an empty planner
void ToolHeadDualExtruderB::RouteE(bool to_b) {
  if (!HasOwnPort())
    return;
  E0_ENABLE_WRITE(!E_ENABLE_ON);      // release the port we are leaving
  SetEPins(to_b ? port_ : port_a_);
  stepper.set_directions();
}


bool ToolHeadDualExtruderB::ReleaseMotor() {
  planner.synchronize();
  e_dir_side = -1;
  RouteE(false);
  stepper.set_directions();
  const ErrCode ret = SwitchMotor(DUAL_B_SUB_INDEX, DUAL_MOTOR_NONE);
  return ret == E_SUCCESS && SwitchMotor(0, active_extruder) == E_SUCCESS;
}


ErrCode ToolHeadDualExtruderB::SwitchMotor(uint8_t sub_index, uint8_t motor) {
  CanStdFuncCmd_t cmd;
  uint8_t buffer[8] = {motor};
  cmd.id     = MODULE_FUNC_SWITCH_EXTRUDER;
  cmd.data   = buffer;
  cmd.length = 1;

  // the lift may move, the module does not report temperatures meanwhile
  if (sub_index == DUAL_B_SUB_INDEX) dual_extruder_b.blocking_ = true;
  // no lift motion for DUAL_MOTOR_NONE, the module does not repeat its last report then
  if (motor != DUAL_MOTOR_NONE) safety.ForgetNozzleState(sub_index == DUAL_B_SUB_INDEX ? 1 : 0);
  ErrCode ret = canhost.SendStdCmdSync(cmd, 5000, 1, sub_index);
  if (sub_index == DUAL_B_SUB_INDEX) {
    dual_extruder_b.last_report_ = millis();
    dual_extruder_b.blocking_ = false;
  }
  if (ret != E_SUCCESS)
    return ret;
  if (buffer[0] != motor)
    return E_FAILURE;
  // stock module firmware echoes 0xFF as well, but leaves the driver enabled
  if (motor == DUAL_MOTOR_NONE && (cmd.length < 2 || buffer[1] != DUAL_MOTOR_NONE_ACK_MARK))
    return E_INVALID_STATE;
  return E_SUCCESS;
}


void ToolHeadDualExtruderB::OnTemperature(const uint8_t *data) {
  temp_[0] = (int16_t)(data[0] << 8 | data[1]);
  temp_[1] = (int16_t)(data[4] << 8 | data[5]);
  overtemp_ = (data[2] & 1) | ((data[6] & 1) << 1);
  last_report_ = millis();
  has_report_ = true;
}

void ToolHeadDualExtruderB::OnHotendType(const uint8_t *data) {
  hotend_type_[0] = data[0] < 10 ? data[0] : 0xFF;
  hotend_type_[1] = data[1] < 10 ? data[1] : 0xFF;
}

void ToolHeadDualExtruderB::OnFilament(const uint8_t *data) {
  filament_[0] = data[0];
  filament_[1] = data[1];
}

void ToolHeadDualExtruderB::OnProbe(const uint8_t *data) {
  for (uint8_t i = 0; i < 3; i++) probe_[i] = data[i];
}


ErrCode ToolHeadDualExtruderB::SendTargets() {
  CanStdFuncCmd_t cmd;
  uint8_t buffer[4];
  for (uint8_t i = 0; i < 2; i++) {
    buffer[2 * i]     = (uint8_t)(target_[i] >> 8);
    buffer[2 * i + 1] = (uint8_t)target_[i];
  }
  cmd.id     = MODULE_FUNC_SET_NOZZLE_TEMP;
  cmd.data   = buffer;
  cmd.length = 4;
  return canhost.SendStdCmd(cmd, DUAL_B_SUB_INDEX);
}


ErrCode ToolHeadDualExtruderB::SetHeater(int16_t celsius, uint8_t e, bool print) {
  if (!IsOnline())
    return E_NO_HEADER;
  if (e > 1 || celsius < 0 || celsius > (print ? DUAL_B_MAX_PRINT_TEMP : DUAL_B_MAX_TARGET_TEMP))
    return E_PARAM;

  if (celsius > 0) {
    if (fault_ != DUAL_B_FAULT_NONE || (action_ban & ACTION_BAN_NO_HEATING_HOTEND))
      return E_EXCEPTION;
    if (hotend_type_[e] == 0xFF || !has_report_ || (millis() - last_report_) > DUAL_B_REPORT_TIMEOUT_MS)
      return E_HARDWARE;
    // only the patched module firmware drops its heaters when CAN is lost
    if (!patched_)
      return E_INVALID_STATE;
  }

  last_cmd_ = millis();
  bench_ = !print;
  watch_restart_[e] = true;
  target_[e] = celsius;
  return SendTargets();
}


void ToolHeadDualExtruderB::HeatersOff() {
  if (!IsOnline())
    return;
  target_[0] = target_[1] = 0;
  SendTargets();
}


void ToolHeadDualExtruderB::Fault(DualBFault fault, uint8_t e) {
  fault_ = fault;
  SERIAL_ERROR_START();
  SERIAL_ECHOLNPAIR("head B fault ", (int)fault, " hotend ", (int)e, " - all heaters off");
  thermalManager.disable_all_heaters();   // head A and bed, also calls HeatersOff()
  HeatersOff();
  // stop a running print
  if (systemservice.GetCurrentStatus() != SYSTAT_IDLE)
    systemservice.ThrowException(side_ ? EHOST_HOTEND1 : EHOST_HOTEND0, ETYPE_TEMP_RUNAWAY);
  // a stuck heater does not listen to CAN: cut 24 V, comes back after a restart
  if (fault == DUAL_B_FAULT_OVERTEMP)
    disable_power_domain(IsAddonPort(port_) ? POWER_DOMAIN_ADDON : POWER_DOMAIN_HOTEND);
}


bool ToolHeadDualExtruderB::ClearFault() {
  if (fault_ == DUAL_B_FAULT_OVERTEMP)
    return false;
  if (target_[0] || target_[1])
    return false;
  fault_ = DUAL_B_FAULT_NONE;
  return true;
}


void ToolHeadDualExtruderB::CheckHeater(uint8_t e, uint32_t now) {
  const int16_t target = target_[e] * 10;
  const int16_t temp   = temp_[e];

  if (target <= 0)
    return;

  if (temp < DUAL_B_MIN_TEMP) {
    Fault(DUAL_B_FAULT_MINTEMP, e);
    return;
  }

  if (watch_restart_[e]) {
    watch_restart_[e] = false;
    reached_[e]    = false;
    watch_temp_[e] = temp;
    watch_time_[e] = now;
  }

  if (!reached_[e]) {
    if (temp >= target - DUAL_B_NEAR_TARGET) {
      reached_[e]    = true;
      watch_time_[e] = now;
    }
    else if (temp >= watch_temp_[e] + DUAL_B_RISE_MIN) {
      watch_temp_[e] = temp;
      watch_time_[e] = now;
    }
    else if (now - watch_time_[e] > DUAL_B_RISE_PERIOD_MS) {
      Fault(DUAL_B_FAULT_NOT_HEATING, e);
    }
  }
  else if (temp >= target - DUAL_B_DROP_MAX) {
    watch_time_[e] = now;
  }
  else if (now - watch_time_[e] > DUAL_B_DROP_PERIOD_MS) {
    Fault(DUAL_B_FAULT_TEMP_DROP, e);
  }
}


// heat break fan, must also run while the head is parked
void ToolHeadDualExtruderB::NozzleFan() {
  uint8_t speed = fan_speed_;
  if (target_[0] > 0 || target_[1] > 0 || temp_[0] >= 600 || temp_[1] >= 600)
    speed = 255;
  else if (temp_[0] < 580 && temp_[1] < 580)
    speed = 0;

  if (speed == fan_speed_)
    return;

  CanStdFuncCmd_t cmd;
  uint8_t buffer[2] = {0, speed};
  cmd.id     = MODULE_FUNC_SET_FAN3;
  cmd.data   = buffer;
  cmd.length = 2;
  if (canhost.SendStdCmd(cmd, DUAL_B_SUB_INDEX) == E_SUCCESS)
    fan_speed_ = speed;
}


// called by the CAN event task
void ToolHeadDualExtruderB::Process() {
  if (!IsOnline())
    return;

  const uint32_t now = millis();
  if (now - last_check_ < 500)
    return;
  last_check_ = now;

  if (motor_off_pending_) {
    motor_off_pending_ = false;
    patched_ = (SwitchMotor(DUAL_B_SUB_INDEX, DUAL_MOTOR_NONE) == E_SUCCESS);
    if (!patched_)
      SERIAL_ECHOLNPGM("head B: E driver NOT disabled (stock module firmware?)");
  }

  if (hotend_type_[0] == 0xFF || hotend_type_[1] == 0xFF) {
    Request(MODULE_FUNC_REPORT_NOZZLE_TYPE);
  }

  if (offset_known_ != 0x7) Request(MODULE_FUNC_REPORT_HOTEND_OFFSET);
  if (filament_[0] == 0xFF) Request(MODULE_FUNC_RUNOUT_SENSOR_STATE);

  NozzleFan();

  if (target_[0] == 0 && target_[1] == 0) {
    // repeat "off" while something is wrong or a nozzle is hot, a frame may get lost
    if (fault_ != DUAL_B_FAULT_NONE || temp_[0] >= 500 || temp_[1] >= 500) SendTargets();
    return;
  }

  if (action_ban & ACTION_BAN_NO_HEATING_HOTEND) {
    HeatersOff();
    return;
  }

  // use a fresh time stamp, the calls above may have blocked
  const uint32_t t = millis();
  if (blocking_)
    return;     // bounded by the time outs of SwitchMotor() and GoHome()
  if (t - last_report_ > DUAL_B_REPORT_TIMEOUT_MS)
    Fault(DUAL_B_FAULT_NO_REPORT, 0);
  else if (overtemp_)
    Fault(DUAL_B_FAULT_OVERTEMP, overtemp_ & 1 ? 0 : 1);
  else if (bench_ && t - last_cmd_ > DUAL_B_MAX_ON_TIME_MS) {
    SERIAL_ECHOLNPGM("head B: test time over, heaters off");
    HeatersOff();
  }
  else {
    CheckHeater(0, t);
    CheckHeater(1, t);
    // refresh targets; a lost frame must not leave an old value in the module
    if (SendTargets() != E_SUCCESS)
      Fault(DUAL_B_FAULT_CAN_SEND, 0);
  }
}


void ToolHeadDualExtruderB::Report() {
  if (!IsOnline()) {
    SERIAL_ECHOLNPGM("head B: not found");
    return;
  }
  SERIAL_ECHOPAIR("head B: id ", (unsigned long)(mac() & MODULE_MAC_ID_MASK));
  SERIAL_ECHOPAIR(" port ", (int)port_ + 1);
  if (!HasOwnPort()) SERIAL_ECHOPGM(" (split)");
  SERIAL_ECHOLNPAIR(" fault ", (int)fault_);
  for (uint8_t e = 0; e < 2; e++) {
    SERIAL_ECHOPAIR(" H", (int)e, " temp ", temp_[e] / 10.0f);
    SERIAL_ECHOPAIR(" target ", (int)target_[e]);
    SERIAL_ECHOPAIR(" hotend ", (int)hotend_type_[e]);
    SERIAL_ECHOLNPAIR(" filament_raw ", (int)filament_[e]);
  }
  SERIAL_ECHOPAIR(" probes_raw ", (int)probe_[0]);
  SERIAL_ECHOPAIR(" ", (int)probe_[1]);
  SERIAL_ECHOLNPAIR(" ", (int)probe_[2]);
  SERIAL_ECHOLNPAIR(" ms since last report ", (unsigned long)(millis() - last_report_));
  SERIAL_ECHOPAIR(" selected ", active_ ? (int)ActiveTool() : -1);
  SERIAL_ECHOLNPAIR(" lift homed ", (int)homed_);
  SERIAL_ECHOPAIR(" part fans ", (int)part_fan_[0]);
  SERIAL_ECHOLNPAIR(" ", (int)part_fan_[1]);
  ReportOffsets();
}


// ---------------------------------------------------------------------------
// T2/T3
// ---------------------------------------------------------------------------

volatile bool head_b_active = false;

int16_t head_b_temperature(uint8_t side, bool target) {
  return target ? dual_extruder_b.Target(side & 1) : (int16_t)dual_extruder_b.Temp(side & 1);
}


void ToolHeadDualExtruderB::Request(func_id_t id) {
  CanStdFuncCmd_t cmd;
  cmd.id     = id;
  cmd.data   = NULL;
  cmd.length = 0;
  canhost.SendStdCmd(cmd, DUAL_B_SUB_INDEX);
}


// T3 relative to T2: same window as for head A, otherwise the nominal value is kept
static bool OffsetPlausible(uint8_t axis, float value) {
  static const float low[3]  = {24.8, -1.2, -2.7};
  static const float high[3] = {27.2,  1.2, -0.3};
  return !isnan(value) && value >= low[axis] && value <= high[axis];
}


void ToolHeadDualExtruderB::OnHotendOffset(const uint8_t *data) {
  float value;
  if (data[0] > 2)
    return;
  // not while the frame depends on it, and nothing that was sent before the last change
  if (active_ || millis() - offset_set_ms_ < 1000)
    return;
  memcpy(&value, data + 1, sizeof(value));
  if (OffsetPlausible(data[0], value))
    offset_stored_[data[0]] = value;
  offset_known_ |= 1 << data[0];
}


// the module checks with its optocouplers whether the right nozzle is where it should be
void ToolHeadDualExtruderB::OnExtruderInfo(const uint8_t *data) {
  safety.OnNozzleState(1, data[0] != 0);
}


// see ToolHeadDualExtruder::SetPartFans()
void ToolHeadDualExtruderB::SetPartFans(uint8_t left, uint8_t right, uint8_t last_speed) {
  CanStdFuncCmd_t cmd;
  uint8_t buffer[8] = {0, last_speed, PART_FAN_SPLIT_MARK, left, right};
  cmd.id     = MODULE_FUNC_SET_FAN1;
  cmd.data   = buffer;
  cmd.length = 5;
  if (IsOnline() && canhost.SendStdCmd(cmd, DUAL_B_SUB_INDEX) == E_SUCCESS) {
    part_fan_[0] = left;
    part_fan_[1] = right;
  }
}


int8_t ToolHeadDualExtruderB::ToolFromCommand() {
  if (!IsOnline())
    return -1;
  if (parser.seenval('T')) {
    const int8_t t = parser.value_byte();
    return (t == 2 || t == 3) ? t : -1;
  }
  return active_ ? (int8_t)ActiveTool() : -1;
}


ErrCode ToolHeadDualExtruderB::SetOffset(uint8_t tool, uint8_t axis, float value) {
  if (axis > Z_AXIS || isnan(value))
    return E_PARAM;

  if (tool == 2) {
    if (value < -20 || value > 20)
      return E_PARAM;
    offset_left_[axis] = value;
    offset_changed_ = true;
    return E_SUCCESS;
  }

  value -= offset_left_[axis];
  if (!OffsetPlausible(axis, value))
    return E_PARAM;
  // a start G-code may repeat this for every print: do not wear out the flash of the module
  if (ABS(value - offset_stored_[axis]) < 0.0005f)
    return E_SUCCESS;

  uint8_t buffer[8];
  CanStdFuncCmd_t cmd;
  buffer[0] = axis;
  memcpy(buffer + 1, &value, sizeof(value));
  cmd.id     = MODULE_FUNC_SET_HOTEND_OFFSET;
  cmd.data   = buffer;
  cmd.length = 1 + sizeof(value);
  if (!IsOnline() || canhost.SendStdCmd(cmd, DUAL_B_SUB_INDEX) != E_SUCCESS)
    return E_FAILURE;
  offset_stored_[axis] = value;
  offset_set_ms_ = millis();
  offset_known_ = 0;          // read back what the module has stored
  return E_SUCCESS;
}


void ToolHeadDualExtruderB::ReportOffsets() {
  for (uint8_t t = 2; t < 4; t++) {
    SERIAL_ECHOPAIR("  M218 T", (int)t);
    SERIAL_ECHOPAIR(" X", Offset(t, X_AXIS));
    SERIAL_ECHOPAIR(" Y", Offset(t, Y_AXIS));
    SERIAL_ECHOLNPAIR_F(" Z", Offset(t, Z_AXIS), 3);
  }
  SERIAL_ECHOPAIR(" live Z T2 ", LiveZ(0));
  SERIAL_ECHOLNPAIR(" T3 ", LiveZ(1));
  SERIAL_ECHOPAIR(" T2->T3 stored in head B: X", offset_stored_[X_AXIS]);
  SERIAL_ECHOPAIR(" Y", offset_stored_[Y_AXIS]);
  SERIAL_ECHOLNPAIR_F(" Z", offset_stored_[Z_AXIS], 3);
}


// ---- live Z offset ----

// touchscreen events are handled while a move is waited for: refuse them meanwhile
struct BusyGuard {
  volatile bool &flag;
  const bool old;
  BusyGuard(volatile bool &f) : flag(f), old(f) { flag = true; }
  ~BusyGuard() { flag = old; }
};

struct LiveZRecord {
  uint32_t magic;
  int16_t  um[2];         // 0.001 mm
  uint8_t  set;
  uint8_t  check;
};
#define LIVE_Z_MAGIC  (0x325A5442UL)

static uint8_t live_z_check(const LiveZRecord &r) {
  const uint8_t *p = (const uint8_t *)&r;
  uint8_t sum = 0x5A;
  for (uint8_t i = 0; i < offsetof(LiveZRecord, check); i++) sum = (sum << 1 | sum >> 7) ^ p[i];
  return sum;
}


void ToolHeadDualExtruderB::LoadLiveZ() {
  LiveZRecord r;
  memcpy(&r, (const void *)(FLASH_MARLIN_EEPROM + DUAL_B_LIVE_Z_ADDR), sizeof(r));
  if (r.magic != LIVE_Z_MAGIC || r.check != live_z_check(r))
    return;
  for (uint8_t i = 0; i < 2; i++) {
    const float v = r.um[i] / 1000.0f;
    if (TEST(r.set, i) && v >= LIVE_Z_OFFSET_FLOOR && v <= LIVE_Z_OFFSET_MAX) {
      live_z_[i] = v;
      SBI(live_z_set_, i);
    }
  }
}


// the settings (bed mesh ...) in the same flash pages are read and written back unchanged
void ToolHeadDualExtruderB::SaveLiveZ() {
  if (!live_z_changed_)
    return;
  live_z_changed_ = false;

  LiveZRecord r;
  memset(&r, 0, sizeof(r));
  r.magic = LIVE_Z_MAGIC;
  for (uint8_t i = 0; i < 2; i++) r.um[i] = (int16_t)LROUND(live_z_[i] * 1000);
  r.set   = live_z_set_;
  r.check = live_z_check(r);

  int pos = DUAL_B_LIVE_Z_ADDR;
  uint16_t crc = 0;
  persistentStore.access_start();
  persistentStore.write_data(pos, (const uint8_t *)&r, sizeof(r), &crc);
  persistentStore.access_finish();
}


// ---- offset of T2, separate record ----

struct OffsetRecord {
  uint32_t magic;
  int16_t  um[3];
  uint16_t check;
};
#define OFFSET_MAGIC  (0x4F325A42UL)

static uint16_t offset_check(const OffsetRecord &r) {
  const uint8_t *p = (const uint8_t *)&r;
  uint16_t sum = 0xA55A;
  for (uint8_t i = 0; i < offsetof(OffsetRecord, check); i++) sum = (uint16_t)(sum << 3 | sum >> 13) ^ p[i];
  return sum;
}


void ToolHeadDualExtruderB::LoadOffset() {
  OffsetRecord r;
  memcpy(&r, (const void *)(FLASH_MARLIN_EEPROM + DUAL_B_OFFSET_ADDR), sizeof(r));
  if (r.magic != OFFSET_MAGIC || r.check != offset_check(r))
    return;
  LOOP_XYZ(i) offset_left_[i] = r.um[i] / 1000.0f;
}


void ToolHeadDualExtruderB::SaveOffset() {
  if (!offset_changed_)
    return;
  offset_changed_ = false;

  OffsetRecord r;
  memset(&r, 0, sizeof(r));
  r.magic = OFFSET_MAGIC;
  LOOP_XYZ(i) r.um[i] = (int16_t)LROUND(offset_left_[i] * 1000);
  r.check = offset_check(r);

  int pos = DUAL_B_OFFSET_ADDR;
  uint16_t crc = 0;
  persistentStore.access_start();
  persistentStore.write_data(pos, (const uint8_t *)&r, sizeof(r), &crc);
  persistentStore.access_finish();
}


float ToolHeadDualExtruderB::LiveZ(uint8_t side) {
  return TEST(live_z_set_, side) ? live_z_[side] : levelservice.live_z_offset(side);
}


// move the nozzle, but keep its coordinate
void ToolHeadDualExtruderB::MoveLiveZ(float distance) {
  planner.synchronize();
  const float z = current_position[Z_AXIS];
  do_blocking_move_to_z(z + distance, 5);
  planner.synchronize();
  current_position[Z_AXIS] = z;
  sync_plan_position();
  live_z_applied_ += distance;
}


ErrCode ToolHeadDualExtruderB::SetLiveZ(uint8_t side, float value) {
  if (side > 1 || value < levelservice.live_z_min() || value > LIVE_Z_OFFSET_MAX)
    return E_PARAM;
  if (axis_is_homing || busy_)
    return E_BUSY;
  BusyGuard guard(busy_);
  live_z_[side] = value;
  SBI(live_z_set_, side);
  live_z_changed_ = true;
  if (active_ && side == side_)
    MoveLiveZ(value - live_z_applied_);
  return E_SUCCESS;
}


ErrCode ToolHeadDualExtruderB::GoHome() {
  if (!IsOnline())
    return E_NO_HEADER;

  CanStdFuncCmd_t cmd;
  uint8_t buffer[8] = {GO_HOME};
  cmd.id     = MODULE_FUNC_MOVE_TO_DEST;
  cmd.data   = buffer;
  cmd.length = 1;

  homed_ = false;
  blocking_ = true;
  safety.ForgetNozzleState(1);
  ErrCode ret = canhost.SendStdCmdSync(cmd, 20000, 1, DUAL_B_SUB_INDEX);
  last_report_ = millis();
  blocking_ = false;

  if (ret == E_SUCCESS && (cmd.length < 2 || buffer[1] != 0))
    ret = E_FAILURE;
  if (ret != E_SUCCESS) {
    SERIAL_ECHOLNPAIR("head B: homing of the lift failed, error ", (int)ret);
    return ret;
  }
  homed_ = true;
  return E_SUCCESS;
}


int8_t ToolHeadDualExtruderB::DropSelection() {
  e_dir_side = -1;
  if (!active_)
    return -1;
  const int8_t tool = ActiveTool();
  planner.synchronize();
  RouteE(false);
  active_ = head_b_active = false;
  safety.SelectHead(0);
  active_extruder = side_a_;
  live_z_applied_ = 0;        // homing starts a new frame
  return tool;
}


// the same physical position gets the coordinates of another tool
void ToolHeadDualExtruderB::ShiftFrame(const float *diff) {
  LOOP_XYZ(i) {
    current_position[i]  += diff[i];
    soft_endstop[i].min  += diff[i];
    soft_endstop[i].max  += diff[i];
  }
  sync_plan_position();
}


// T2 <-> T3, moves the new nozzle to where the old one was, like T0 <-> T1
ErrCode ToolHeadDualExtruderB::SwitchSide(uint8_t side) {
  float diff[XYZ], dest[XYZ];
  const float raise = MAX(0.0f, MIN((float)toolchange_settings.z_raise, soft_endstop[Z_AXIS].max - current_position[Z_AXIS]));
  ErrCode ret = E_SUCCESS;

  LOOP_XYZ(i) {
    diff[i] = Offset(2 + side, i) - Offset(2 + side_, i);
    dest[i] = current_position[i];
  }
  const float z = dest[Z_AXIS];
  dest[Z_AXIS] += raise;
  do_blocking_move_to_z(dest[Z_AXIS], 30);
  MoveLiveZ(-live_z_applied_);

  // raise the right nozzle first, lower it last
  if (side == 0)
    ret = SwitchMotor(DUAL_B_SUB_INDEX, side);
  if (ret != E_SUCCESS)
    return ret;

  side_ = side;
  active_extruder = side;
  ShiftFrame(diff);
  apply_motion_limits(dest);
  do_blocking_move_to(dest[X_AXIS], dest[Y_AXIS], dest[Z_AXIS]);

  if (side == 1)
    ret = SwitchMotor(DUAL_B_SUB_INDEX, side);
  if (ret != E_SUCCESS)
    return ret;

  MoveLiveZ(LiveZ(side));
  do_blocking_move_to_z(z, 30);
  return E_SUCCESS;
}


ErrCode ToolHeadDualExtruderB::SelectTool(uint8_t tool) {
  const uint8_t side = tool - 2;
  ErrCode ret;

  if (!IsOnline() || side > 1)
    return E_NO_HEADER;
  if (!HasOwnPort() || !patched_ || fault_ != DUAL_B_FAULT_NONE)
    return E_INVALID_STATE;
  if (!all_axes_homed())
    return E_NO_HOMED;
  if (active_ && side == side_)
    return E_SUCCESS;

  BusyGuard guard(busy_);
  planner.synchronize();
  if (!homed_ && (ret = GoHome()) != E_SUCCESS)
    return ret;

  const bool leveling_was_active = planner.leveling_active;

  if (active_) {
    set_bed_leveling_enabled(false);
    ret = SwitchSide(side);
    set_bed_leveling_enabled(leveling_was_active);
    return ret;
  }

  // head A -> head B: only the electronics and the coordinates change
  if ((ret = SwitchMotor(DUAL_B_SUB_INDEX, side)) != E_SUCCESS)
    return ret;

  set_bed_leveling_enabled(false);
  levelservice.UnapplyLiveZOffset(active_extruder);

  float diff[XYZ];
  LOOP_XYZ(i) diff[i] = Offset(tool, i) - hotend_offset[i][active_extruder];

  side_a_ = active_extruder;
  side_   = side;
  active_ = head_b_active = true;
  safety.SelectHead(1);
  active_extruder = side;
  e_dir_side = -1;
  RouteE(true);
  ShiftFrame(diff);
  live_z_applied_ = 0;
  MoveLiveZ(LiveZ(side));

  // slicers do not repeat M106 after a tool change: the part fan goes on on the new head
  const uint8_t left = printer_dualextruder.fan_speed(0), right = printer_dualextruder.fan_speed(1);
  if (left || right) {
    printer_dualextruder.SetFan(0, 0);
    SetPartFans(left, right, MAX(left, right));
  }

  set_bed_leveling_enabled(leveling_was_active);
  return E_SUCCESS;
}


ErrCode ToolHeadDualExtruderB::SelectHeadA(uint8_t tool) {
  if (tool > 1)
    return E_PARAM;
  if (!active_)
    return E_SUCCESS;

  BusyGuard guard(busy_);
  planner.synchronize();

  // the lift of head A follows here, its X/Y offset is not driven
  if (tool != side_a_) {
    ErrCode ret = printer_dualextruder.ModuleCtrlToolChange(tool);
    if (ret != E_SUCCESS)
      return ret;
  }

  const bool leveling_was_active = planner.leveling_active;
  set_bed_leveling_enabled(false);

  MoveLiveZ(-live_z_applied_);

  float diff[XYZ];
  LOOP_XYZ(i) diff[i] = hotend_offset[i][tool] - Offset(ActiveTool(), i);

  RouteE(false);
  active_ = head_b_active = false;
  safety.SelectHead(0);
  side_a_ = tool;
  active_extruder = actual_extruder = tool;
  ShiftFrame(diff);

  const uint8_t left = part_fan_[0], right = part_fan_[1];
  if (left || right) {
    SetPartFan(0);
    printer_dualextruder.SetPartFans(left, right, MAX(left, right));
  }
  printer_dualextruder.SelectProbeSensor((probe_sensor_t)(PROBE_SENSOR_LEFT_OPTOCOUPLER + tool));

  levelservice.ApplyLiveZOffset(tool);
  set_bed_leveling_enabled(leveling_was_active);
  stepper.set_directions();
  return E_SUCCESS;
}
