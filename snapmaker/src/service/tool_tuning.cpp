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
  return EXTRUDERS;
}


uint8_t ToolTuning::Selected() {
  return active_extruder;
}


int16_t ToolTuning::Speed(uint8_t tool) {
  return extruders_feedrate_percentage[tool];
}


int16_t ToolTuning::Flow(uint8_t tool) {
  return planner.flow_percentage[tool];
}


void ToolTuning::SetSpeed(int16_t percent, int8_t tool/* = -1*/) {
  LIMIT(percent, 10, 500);
  for (uint8_t t = 0; t < EXTRUDERS; t++) {
    if (tool >= 0 && t != tool) continue;
    extruders_feedrate_percentage[t] = percent;
  }
  if (tool < 0 || tool == Selected())
    feedrate_percentage = percent;
}


void ToolTuning::SetFlow(int16_t percent, uint8_t tool) {
  LIMIT(percent, 10, 500);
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
    v = (int16_t)thermalManager.degHotend(t);
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
    v = (int16_t)thermalManager.degTargetHotend(t);
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
    buff[i++] = printer_dualextruder.fan_speed(t);
    v = (int16_t)LROUND(levelservice.live_z_offset(t) * 1000);
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
    v = Speed(t);
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
    v = Flow(t);
    HWORD_TO_PDU_BYTES_INDE_MOVE(buff, v, i);
  }
  return i;
}
