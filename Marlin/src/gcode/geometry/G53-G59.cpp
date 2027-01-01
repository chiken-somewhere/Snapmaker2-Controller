/**
 * Marlin 3D Printer Firmware
 * Copyright (C) 2019 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (C) 2011 Camiel Gubbels / Erik van der Zalm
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
 *
 */

#include "../gcode.h"
#include "../../module/motion.h"

#if ENABLED(CNC_COORDINATE_SYSTEMS)

#include "../../module/stepper.h"

/**
 * Use the workspaces which belong to the mounted toolhead.
 */
void GcodeSuite::select_toolhead_workspaces(const uint8_t slot) {
  if (slot >= TOOLHEAD_SLOT_COUNT) return;
  float (*table)[XN] = toolhead_coordinate_system[slot];
  if (table == coordinate_system) return;
  // An offset of another toolhead must never stay active
  if (active_coordinate_system >= 0) (void)select_coordinate_system(-1);
  coordinate_system = table;
}

/**
 * Default workspaces. Laser & CNC get a safe Z offset until an origin is set,
 * workspaces of print heads are the same as machine space.
 */
void GcodeSuite::reset_coordinate_systems() {
  memset(toolhead_coordinate_system, 0, sizeof(toolhead_coordinate_system));
  LOOP_L_N(i, MAX_COORDINATE_SYSTEMS) {
    toolhead_coordinate_system[TOOLHEAD_SLOT_LASER][i][Z_AXIS] = SAFE_Z_AXIS_POSITION_SHIFT;
    toolhead_coordinate_system[TOOLHEAD_SLOT_CNC][i][Z_AXIS] = SAFE_Z_AXIS_POSITION_SHIFT;
  }
}

/**
 * Select a coordinate system and update the workspace offset.
 * System index -1 is used to specify machine-native.
 *
 * Homing clears position_shift but keeps the selected system. So always apply
 * the absolute offset, and don't skip it only because the index is the same.
 */
bool GcodeSuite::select_coordinate_system(const int8_t _new) {
  if (!WITHIN(_new, -1, MAX_COORDINATE_SYSTEMS - 1)) return false;
  float new_offset[XN] = { 0 };
  if (_new >= 0) COPY(new_offset, coordinate_system[_new]);
  bool changed = active_coordinate_system != _new;
  LOOP_XN(i) if (position_shift[i] != new_offset[i]) changed = true;
  if (!changed) return false;
  planner.synchronize();
  active_coordinate_system = _new;
  LOOP_XN(i) {
    position_shift[i] = new_offset[i];
    update_workspace_offset((AxisEnum)i);
  }
  return true;
}

/**
 * G53: Apply native workspace to the current move
 *
 * In CNC G-code G53 is a modifier.
 * It precedes a movement command (or other modifiers) on the same line.
 * This is the first command to use parser.chain() to make this possible.
 *
 * Marlin also uses G53 on a line by itself to go back to native space.
 */
void GcodeSuite::G53() {
  const int8_t _system = active_coordinate_system;
  active_coordinate_system = -1;

  // retore workspace to native space
  LOOP_XN(i) {
    position_shift[i] = 0;
    update_workspace_offset((AxisEnum)i);
  }

  if (parser.chain()) { // If this command has more following...
    process_parsed_command();
    // restore work space to pre-workspace
    select_coordinate_system(_system);
  }
}

/**
 * G54-G59.3: Select a new workspace
 *
 * A workspace is an XYZ offset to the machine native space.
 * All workspaces default to 0,0,0 at start, or with EEPROM
 * support they may be restored from a previous session.
 *
 * G92 is used to set the current workspace's offset.
 */
void G54_59(uint8_t subcode=0) {
  const int8_t _space = parser.codenum - 54 + subcode;
  if (_space >= MAX_COORDINATE_SYSTEMS) {
    SERIAL_ERROR_MSG("Only G54-G59 are supported");
    return;
  }
  if (gcode.select_coordinate_system(_space)) {
    SERIAL_ECHOLNPAIR("Select workspace ", _space);
    report_current_position();
  }
}
void GcodeSuite::G54() { G54_59(); }
void GcodeSuite::G55() { G54_59(); }
void GcodeSuite::G56() { G54_59(); }
void GcodeSuite::G57() { G54_59(); }
void GcodeSuite::G58() { G54_59(); }
void GcodeSuite::G59() { G54_59(parser.subcode); }

#endif // CNC_COORDINATE_SYSTEMS
