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
#include "../service/swap_position.h"

// marlin headers
#include "src/Marlin.h"
#include "src/gcode/gcode.h"

/* M3102: position for swapping the toolhead by hand, stored by M500
 *
 *   M3102              report
 *   M3102 X<> Y<> Z<>  set, machine coordinates (G53) of the left nozzle
 *   M3102 S            take the current position
 *   M3102 P            move there
 *   M3102 R            back to default
 */
void GcodeSuite::M3102() {
  if (parser.seen('R')) swap_position.Reset();

  if (parser.seen('S') && swap_position.Teach() != E_SUCCESS)
    SERIAL_ERROR_MSG("M3102 S: G28 first");

  LOOP_XYZ(i) {
    if (parser.seenval(axis_codes[i]) && !swap_position.SetLogical(i, parser.value_linear_units())) {
      SERIAL_ERROR_START();
      SERIAL_ECHOPAIR("M3102: out of range: ", axis_codes[i]);
      SERIAL_EOL();
    }
  }

  SERIAL_ECHO_START();
  SERIAL_ECHOPAIR("M3102 X", swap_position.GetLogical(X_AXIS));
  SERIAL_ECHOPAIR(" Y", swap_position.GetLogical(Y_AXIS));
  SERIAL_ECHOPAIR(" Z", swap_position.GetLogical(Z_AXIS));
  if (!swap_position.is_set) SERIAL_ECHOPGM(" (default)");
  SERIAL_EOL();

  if (parser.seen('P')) {
    const ErrCode ret = swap_position.MoveTo();
    if (ret == E_NO_HOMED)
      SERIAL_ERROR_MSG("M3102 P: G28 first");
    else if (ret != E_SUCCESS)
      SERIAL_ERROR_MSG("M3102 P: not possible now");
  }
}
