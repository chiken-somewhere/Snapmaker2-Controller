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

#include "../../../inc/MarlinConfig.h"

#if HAS_FILAMENT_SENSOR

#include "../../gcode.h"
#include "../../../../../snapmaker/src/module/toolhead_dualextruder_b.h"
#include "../../../feature/runout.h"

/**
 * M412: Enable / Disable filament runout detection
 *
 *  S<bool>  - Enable / disable detection
 *  T<index> - Only for this nozzle (T2/T3: second dual extruder), all nozzles if omitted
 *  R        - Reset the detection
 *
 *  Without S / R / H report the state. Store it with M500.
 */
void GcodeSuite::M412() {
  const uint8_t nozzles = ModuleBase::toolhead() == MODULE_TOOLHEAD_DUALEXTRUDER ? (dual_extruder_b.IsOnline() ? 4 : EXTRUDERS) : 1;

  int8_t e = -1;
  if (parser.seen('T')) {
    const int t = parser.has_value() ? parser.value_int() : -1;
    if (!WITHIN(t, 0, nozzles - 1)) {
      SERIAL_ERROR_MSG("M412 invalid nozzle");
      return;
    }
    e = t;
  }

  if (parser.seen("RS"
    #if ENABLED(HOST_ACTION_COMMANDS)
      "H"
    #endif
  )) {
    #if ENABLED(HOST_ACTION_COMMANDS)
      if (parser.seen('H')) runout.host_handling = parser.value_bool();
    #endif
    const bool seenR = parser.seen('R'), seenS = parser.seen('S');
    if (seenS) {
      const bool on = parser.value_bool();
      LOOP_L_N(i, nozzles) if (e < 0 || e == i) runout.set_tool_enabled(i, on);
      // if user disable runout checking of the active nozzle, clear exception
      if (!runout.is_enabled(active_extruder))
        systemservice.ClearExceptionByFaultFlag(FAULT_FLAG_FILAMENT);
    }
    if (seenR || seenS) runout.reset();
  }
  else {
    LOOP_L_N(i, nozzles) if (e < 0 || e == i) {
      SERIAL_ECHO_START();
      SERIAL_ECHOPAIR("Filament runout T", int(i), " ");
      serialprintln_onoff(runout.is_tool_enabled(i));
    }
  }
}

#endif // HAS_FILAMENT_SENSOR
