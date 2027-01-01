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
#include "tool_tuning.h"

#include "../common/config.h"
#include "../common/protocol_sstp.h"
#include "../module/module_base.h"
#include "../module/toolhead_dualextruder.h"
#include "../module/toolhead_dualextruder_b.h"
#include "bed_level.h"

#include "src/inc/MarlinConfig.h"
#include "src/module/motion.h"
#include "src/module/planner.h"
#include "src/module/temperature.h"

#define REPORT_VERSION (1)

ToolTuning tool_tuning;


uint8_t ToolTuning::Count() {
  if (ModuleBase::toolhead() != MODULE_TOOLHEAD_DUALEXTRUDER)
    return 1;
  return dual_extruder_b.IsOnline() ? 4 : EXTRUDERS;
}


uint8_t ToolTuning::Selected() {
  return dual_extruder_b.IsActive() ? dual_extruder_b.ActiveTool() : active_extruder;
}


int16_t ToolTuning::Speed(uint8_t tool) {
  if (tool >= EXTRUDERS) return speed_b_[(tool - EXTRUDERS) & 1];
  return extruders_feedrate_percentage[tool];
}


int16_t ToolTuning::Flow(uint8_t tool) {
  if (tool >= EXTRUDERS) return flow_b_[(tool - EXTRUDERS) & 1];
  return planner.flow_percentage[tool];
}


void ToolTuning::SetSpeed(int16_t percent, int8_t tool/* = -1*/) {
  LIMIT(percent, 10, 500);
  for (uint8_t t = 0; t < TOOL_TUNING_MAX_TOOLS; t++) {
    if (tool >= 0 && t != tool) continue;
    if (t >= EXTRUDERS) {
      speed_b_[t - EXTRUDERS] = percent;
      continue;
    }
    extruders_feedrate_percentage[t] = percent;
  }
  if (tool < 0 || tool == Selected())
    feedrate_percentage = percent;
}


void ToolTuning::SetFlow(int16_t percent, uint8_t tool) {
  LIMIT(percent, 10, 500);
  if (tool >= EXTRUDERS) {
    flow_b_[(tool - EXTRUDERS) & 1] = percent;
    return;
  }
  planner.flow_percentage[tool] = percent;
  planner.refresh_e_factor(tool);
}


void ToolTuning::ApplySpeed() {
  if (ModuleBase::toolhead() == MODULE_TOOLHEAD_DUALEXTRUDER)
    feedrate_percentage = Speed(Selected());
}


void ToolTuning::Report() {
  for (uint8_t t = 0; t < Count(); t++) {
    SERIAL_ECHOPAIR("T", (int)t);
    SERIAL_ECHOPAIR(" speed ", (int)Speed(t));
    SERIAL_ECHOLNPAIR(" % flow ", (int)Flow(t));
  }
}


uint8_t ToolTuning::Write(uint8_t *buff) {
  uint8_t i = 0;
  int16_t v;
  const uint8_t count = Count();

  buff[i++] = REPORT_VERSION;
  buff[i++] = count;
  buff[i++] = Selected();
  for (uint8_t t = 0; t < count; t++) {
    const bool b = t >= EXTRUDERS;
    const uint8_t side = t - EXTRUDERS;
    v = (int16_t)(b ? dual_extruder_b.Temp(side) : thermalManager.degHotend(t));
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
    v = (int16_t)(b ? dual_extruder_b.Target(side) : thermalManager.degTargetHotend(t));
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
    buff[i++] = b ? dual_extruder_b.PartFan(side) : printer_dualextruder.fan_speed(t);
    v = (int16_t)LROUND((b ? dual_extruder_b.LiveZ(side) : levelservice.live_z_offset(t)) * 1000);
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
    v = Speed(t);
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
    v = Flow(t);
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
  }
  return i;
}
