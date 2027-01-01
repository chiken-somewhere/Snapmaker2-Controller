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
#include "../module/toolhead_dualextruder_b.h"
#include "../service/bed_level.h"
#include "../service/safety.h"

// marlin headers
#include "src/Marlin.h"
#include "src/gcode/gcode.h"

/* M3101: limits and protection, stored by M500
 *
 *   M3101             report
 *   M3101 P<0|1>      pause the print if a nozzle of the dual extruder is pushed up
 *   M3101 B<minutes>  switch the bed off if it does not get warmer for this time, 0 = never
 *   M3101 Z<mm>       lowest live Z offset, -5 to 0
 */
void GcodeSuite::M3101() {
  if (parser.seenval('P')) safety.pause_on_lift = parser.value_bool() ? 1 : 0;

  if (parser.seenval('B')) {
    const int minutes = parser.value_int();
    if (WITHIN(minutes, 0, SAFETY_BED_MINUTES_MAX))
      safety.bed_minutes = minutes;
    else
      SERIAL_ERROR_MSG("M3101 B: 0 to 60 minutes");
  }

  if (parser.seenval('Z') && !levelservice.live_z_min(parser.value_linear_units()))
    SERIAL_ERROR_MSG("M3101 Z: -5 to 0, and not above a live Z offset in use (see M218)");

  SERIAL_ECHO_START();
  SERIAL_ECHOPAIR("M3101 P", (int)safety.pause_on_lift);
  SERIAL_ECHOPAIR(" B", (int)safety.bed_minutes);
  SERIAL_ECHOLNPAIR(" Z", levelservice.live_z_min());
}
