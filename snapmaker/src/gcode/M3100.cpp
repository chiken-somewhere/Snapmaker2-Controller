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
#include "../module/toolhead_dualextruder.h"
#include "../module/toolhead_dualextruder_b.h"
#include "../service/system.h"

// marlin headers
#include "src/Marlin.h"
#include "src/gcode/gcode.h"
#include "src/module/motion.h"
#include "src/module/planner.h"
#include "src/module/stepper.h"
#include "src/module/stepper_indirection.h"
#include "src/module/temperature.h"

static bool switch_ok(const char *name, ErrCode ret) {
  if (ret == E_SUCCESS) return true;
  SERIAL_ECHOPAIR(name, ": motor switch failed, error ");
  SERIAL_ECHOLN((int)ret);
  if (ret == E_INVALID_STATE) SERIAL_ECHOLNPGM("this head still has stock module firmware");
  return false;
}

/* M3100: bench test of a second dual extruder (head B)
 *
 *   M3100             report both heads
 *   M3100 H<0|1> S<C> heat hotend of head B (0 = left, 1 = right, S0 = off)
 *   M3100 E<0..3>     enable exactly one E driver: 0/1 = head A, 2/3 = head B
 *   M3100 X           head B off, head A back to its active extruder
 *   M3100 R           clear a head B fault (heaters stay off)
 */
void GcodeSuite::M3100() {
  if (ModuleBase::toolhead() != MODULE_TOOLHEAD_DUALEXTRUDER) {
    SERIAL_ECHOLNPAIR("no dual extruder configured, heads seen on CAN: ", (int)ToolHeadDualExtruderB::heads_found_);
    ToolHeadDualExtruderB::ReportProbe();
    return;
  }

  const bool heat = parser.seen('H'), motor = parser.seen('E'),
             off = parser.seen('X'), reset = parser.seen('R');

  if (!heat && !motor && !off && !reset) {
    SERIAL_ECHOLNPAIR("head A: id ", (unsigned long)(canhost.mac(printer_dualextruder.MacIndex()) & MODULE_MAC_ID_MASK));
    SERIAL_ECHOLNPAIR(" port ", (int)ToolHeadDualExtruderB::PortA() + 1);
    for (uint8_t e = 0; e < 2; e++) {
      SERIAL_ECHOPAIR(" H", (int)e, " temp ", thermalManager.degHotend(e));
      SERIAL_ECHOLNPAIR(" target ", (int)thermalManager.degTargetHotend(e));
    }
    SERIAL_ECHOPAIR(" part fans ", (int)printer_dualextruder.fan_speed(0));
    SERIAL_ECHOLNPAIR(" ", (int)printer_dualextruder.fan_speed(1));
    dual_extruder_b.Report();
    ToolHeadDualExtruderB::ReportProbe();
    return;
  }

  if (!dual_extruder_b.IsOnline()) {
    SERIAL_ECHOLNPGM("head B: not found");
    return;
  }

  if ((motor || off) && dual_extruder_b.IsActive()) {
    SERIAL_ECHOLNPGM("M3100 E/X: select T0 first");
    return;
  }

  // switching off is always allowed, everything else only while idle
  if (off) {
    dual_extruder_b.HeatersOff();
    SERIAL_ECHOLNPGM(dual_extruder_b.ReleaseMotor() ? "head A active" : "motor switch failed");
    return;
  }

  if (heat && parser.seenval('S') && parser.value_int() == 0) {
    dual_extruder_b.SetHeater(0, parser.byteval('H'));
    return;
  }

  if (systemservice.GetCurrentStatus() != SYSTAT_IDLE) {
    SERIAL_ECHOLNPGM("M3100: only while idle");
    return;
  }

  if (reset) {
    SERIAL_ECHOLNPGM(dual_extruder_b.ClearFault() ? "fault cleared" : "not possible: heaters still on, or overtemperature (restart needed)");
    return;
  }

  if (heat) {
    if (!parser.seenval('S')) {
      SERIAL_ECHOLNPGM("M3100 H needs S");
      return;
    }
    const int16_t celsius = parser.value_int();
    const uint8_t e = parser.byteval('H', 0xFF);
    const ErrCode ret = dual_extruder_b.SetHeater(celsius, e);
    if (ret != E_SUCCESS) SERIAL_ECHOLNPAIR("head B: heating refused, error ", (int)ret);
    return;
  }

  const uint8_t tool = parser.byteval('E', 0xFF);
  if (tool > 3) {
    SERIAL_ECHOLNPGM("M3100 E0..E3");
    return;
  }
  planner.synchronize();
  dual_extruder_b.RouteE(false);
  // Split cable: STEP/DIR/ENABLE are shared by all four motors, break before make.
  // With its own port head B gets separate signals, head A may keep stock firmware.
  if (!dual_extruder_b.HasOwnPort() &&
      !switch_ok("head A", ToolHeadDualExtruderB::SwitchMotor(0, DUAL_MOTOR_NONE))) return;
  if (!switch_ok("head B", ToolHeadDualExtruderB::SwitchMotor(DUAL_B_SUB_INDEX, DUAL_MOTOR_NONE))) return;
  if (switch_ok("select", ToolHeadDualExtruderB::SwitchMotor(tool / 2, tool % 2))) {
    e_dir_side = tool % 2;
    dual_extruder_b.RouteE(tool >= 2);
    stepper.set_directions();
    SERIAL_ECHOLNPAIR("E driver on: ", (int)tool);
  }
}
