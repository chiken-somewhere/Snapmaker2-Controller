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
#include "swap_position.h"

#include "../common/debug.h"
#include "../module/module_base.h"
#include "../module/toolhead_dualextruder_b.h"
#include "system.h"

// marlin headers
#include "src/Marlin.h"
#include "src/inc/MarlinConfig.h"
#include "src/module/motion.h"
#include "src/module/planner.h"
#include "src/feature/bedlevel/bedlevel.h"

SwapPosition swap_position;


static float axis_limit(uint8_t axis) {
  return axis == X_AXIS ? X_MAX_POS : axis == Y_AXIS ? Y_MAX_POS : Z_MAX_POS;
}


// position of the selected nozzle relative to the left one of head A
static float nozzle_offset(uint8_t axis) {
  if (ModuleBase::toolhead() != MODULE_TOOLHEAD_DUALEXTRUDER)
    return 0;
  if (dual_extruder_b.IsActive())
    return dual_extruder_b.Offset(dual_extruder_b.ActiveTool(), axis);
  return hotend_offset[axis][active_extruder];
}


float SwapPosition::Get(uint8_t axis) {
  float value;
  if (is_set)
    value = pos[axis];
  else  // like the touchscreen: center of X, end of Y, half height
    value = (axis == X_AXIS ? X_DEF_SIZE * 0.5f : axis == Y_AXIS ? Y_DEF_SIZE : Z_DEF_SIZE * 0.5f) - home_offset[axis];
  return constrain(value, 0, axis_limit(axis));
}


float SwapPosition::GetLogical(uint8_t axis) {
  return Get(axis) + home_offset[axis];
}


void SwapPosition::Materialize() {
  if (is_set) return;
  float tmp[3];
  LOOP_XYZ(i) tmp[i] = Get(i);
  COPY(pos, tmp);
  is_set = 1;
}


bool SwapPosition::SetLogical(uint8_t axis, float value) {
  value -= home_offset[axis];
  if (isnan(value) || value < -0.01f || value > axis_limit(axis) + 0.01f)
    return false;
  Materialize();
  pos[axis] = constrain(value, 0, axis_limit(axis));
  return true;
}


ErrCode SwapPosition::Teach() {
  if (!all_axes_homed())
    return E_NO_HOMED;
  planner.synchronize();
  LOOP_XYZ(i) pos[i] = constrain(current_position[i] - nozzle_offset(i), 0, axis_limit(i));
  is_set = 1;
  return E_SUCCESS;
}


ErrCode SwapPosition::MoveTo() {
  if (!all_axes_homed())
    return E_NO_HOMED;

  // in a print the G-code may use it, but never with a laser or a spindle
  const SysStatus status = systemservice.GetCurrentStatus();
  const bool printer = ModuleBase::toolhead() == MODULE_TOOLHEAD_3DP || ModuleBase::toolhead() == MODULE_TOOLHEAD_DUALEXTRUDER;
  if (status != SYSTAT_IDLE && !(printer && status == SYSTAT_WORK))
    return E_INVALID_STATE;

  planner.synchronize();
  const bool leveling_was_active = planner.leveling_active;
  set_bed_leveling_enabled(false);

  float target[XYZ];
  LOOP_XYZ(i) target[i] = constrain(Get(i) + nozzle_offset(i), soft_endstop[i].min, soft_endstop[i].max);

  // never go down before X and Y are there
  if (target[Z_AXIS] > current_position[Z_AXIS])
    do_blocking_move_to_z(target[Z_AXIS], 30);
  do_blocking_move_to_xy(target[X_AXIS], target[Y_AXIS], 50);
  do_blocking_move_to_z(target[Z_AXIS], 30);

  set_bed_leveling_enabled(leveling_was_active);
  return E_SUCCESS;
}
