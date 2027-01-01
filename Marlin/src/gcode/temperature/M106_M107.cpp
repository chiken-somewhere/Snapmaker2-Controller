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

#include "../../inc/MarlinConfig.h"

//#if FAN_COUNT > 0

#include "../gcode.h"
#include "../../module/motion.h"
#include "../../module/temperature.h"

#if (MOTHERBOARD == BOARD_SNAPMAKER_2_0)
  #include "../../../../snapmaker/src/module/toolhead_3dp.h"
  #include "../../../../snapmaker/src/module/toolhead_dualextruder.h"
  #include "../../../../snapmaker/src/module/toolhead_dualextruder_b.h"
#endif

#if ENABLED(SINGLENOZZLE)
  #define _ALT_P active_extruder
  #define _CNT_P EXTRUDERS
#else
  #define _ALT_P MIN(active_extruder, FAN_COUNT - 1)
  #define _CNT_P FAN_COUNT
#endif

#if (MOTHERBOARD == BOARD_SNAPMAKER_2_0)
  /**
   * Part fans of the dual extruders.
   *   P0/P1          left/right fan of T0/T1
   *   P2/P3          left/right fan of T2/T3 (second dual extruder)
   *   T<tool>        both fans of the head with this tool
   *   neither        both fans of the selected head
   * A head with stock module firmware always runs both fans together.
   */
  static void set_dual_part_fans(const uint8_t speed) {
    const bool online_b = dual_extruder_b.IsOnline();
    bool head_b = dual_extruder_b.IsActive();
    int8_t side = -1;

    if (parser.seenval('T')) {
      const uint8_t t = parser.value_byte();
      head_b = online_b && (t == 2 || t == 3);
    }
    else if (parser.seenval('P')) {
      uint8_t p = parser.value_byte();
      NOMORE(p, online_b ? 3 : 1);
      head_b = p > 1;
      side   = p & 1;
    }

    uint8_t left  = head_b ? dual_extruder_b.PartFan(0) : printer_dualextruder.fan_speed(0),
            right = head_b ? dual_extruder_b.PartFan(1) : printer_dualextruder.fan_speed(1);
    if (side != 1) left  = speed;
    if (side != 0) right = speed;

    if (head_b)
      dual_extruder_b.SetPartFans(left, right, speed);
    else
      printer_dualextruder.SetPartFans(left, right, speed);
  }
#endif

/**
 * M106: Set Fan Speed
 *
 *  S<int>   Speed between 0-255
 *  P<index> Fan index, if more than one fan
 *
 * With EXTRA_FAN_SPEED enabled:
 *
 *  T<int>   Restore/Use/Set Temporary Speed:
 *           1     = Restore previous speed after T2
 *           2     = Use temporary speed set with T3-255
 *           3-255 = Set the speed for use with T2
 */
void GcodeSuite::M106() {
  #if (MOTHERBOARD == BOARD_SNAPMAKER_2_0)
    if ((MODULE_TOOLHEAD_3DP != ModuleBase::toolhead()) && \
        (MODULE_TOOLHEAD_DUALEXTRUDER != ModuleBase::toolhead())) return;
    //uint16_t d = parser.seen('A') ? thermalManager.fan_speed[active_extruder] : 255;
    uint16_t s = parser.ushortval('S', 255);
    NOMORE(s, 255U);
    if (MODULE_TOOLHEAD_DUALEXTRUDER == ModuleBase::toolhead())
      set_dual_part_fans(s);
    else
      printer1->SetFan(0, s);

  #else
    const uint8_t p = parser.byteval('P', _ALT_P);

    if (p < _CNT_P) {

      #if ENABLED(EXTRA_FAN_SPEED)
        const uint16_t t = parser.intval('T');
        if (t > 0) return thermalManager.set_temp_fan_speed(p, t);
      #endif
      uint16_t d = parser.seen('A') ? thermalManager.fan_speed[active_extruder] : 255;
      uint16_t s = parser.ushortval('S', d);
      NOMORE(s, 255U);

      thermalManager.set_fan_speed(p, s);
    }
  #endif // (MOTHERBOARD == BOARD_SNAPMAKER_2_0)
}

/**
 * M107: Fan Off
 */
void GcodeSuite::M107() {
  #if (MOTHERBOARD == BOARD_SNAPMAKER_2_0)
  if (MODULE_TOOLHEAD_3DP != ModuleBase::toolhead() && MODULE_TOOLHEAD_DUALEXTRUDER != ModuleBase::toolhead()) return;
    if (MODULE_TOOLHEAD_DUALEXTRUDER == ModuleBase::toolhead())
      set_dual_part_fans(0);
    else
      printer1->SetFan(0, 0);

  #else
    const uint8_t p = parser.byteval('P', _ALT_P);
    thermalManager.set_fan_speed(p, 0);
  #endif
}

//#endif // FAN_COUNT > 0
