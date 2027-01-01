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
#include "../../../../snapmaker/src/snapmaker.h"
#include "../../../../snapmaker/src/service/system.h"
#include "../../../../snapmaker/src/module/toolhead_dualextruder_b.h"
#include "../../module/temperature.h"
#include "../../module/motion.h"
#include "../../module/planner.h"
#include "../../Marlin.h"

#if ENABLED(PRINTJOB_TIMER_AUTOSTART)
  #include "../../module/printcounter.h"
#endif

#if ENABLED(SINGLENOZZLE)
  #include "../../module/tool_change.h"
#endif

/**
 * M104/M109 for T2/T3, returns false if the command is for T0/T1
 */
static bool head_b_heater(const bool wait) {
  const int8_t tool = dual_extruder_b.ToolFromCommand();
  if (tool < 0) return false;
  const uint8_t side = tool - 2;

  const bool no_wait_for_cooling = parser.seenval('S');
  if (!no_wait_for_cooling && !(wait && parser.seenval('R'))) return true;

  const int16_t temp = parser.value_celsius();
  const ErrCode ret = dual_extruder_b.SetHeater(MIN(temp, DUAL_B_MAX_PRINT_TEMP), side, true);
  if (ret != E_SUCCESS) {
    SERIAL_ERROR_START();
    SERIAL_ECHOPAIR("cannot heat T", (int)tool);
    SERIAL_ECHOLNPAIR(", error ", (int)ret);
    if (systemservice.GetCurrentStatus() != SYSTAT_IDLE)
      systemservice.StopTrigger(TRIGGER_SOURCE_EXCEPTION, SSTP_INVALID_OP_CODE);
    return true;
  }
  if (!wait) return true;

  #if ENABLED(PRINTJOB_TIMER_AUTOSTART)
    if (temp > (EXTRUDE_MINTEMP) / 2) print_job_timer.start();
  #endif

  const float window = MAX(1, parser.intval('C', TEMP_WINDOW));
  const uint32_t residency = parser.ulongval('W', TEMP_RESIDENCY_TIME) * 1000UL;
  uint32_t stable_since = 0, next_print = 0;

  wait_for_heatup = true;
  xEventGroupSetBits(sm2_handle->event_group, EVENT_GROUP_WAIT_FOR_HEATING);
  while (wait_for_heatup) {
    const int16_t target = dual_extruder_b.Target(side);
    const float   now_c  = dual_extruder_b.Temp(side);
    const uint32_t now   = millis();
    if (target == 0) break;                                      // switched off or fault
    if (no_wait_for_cooling && now_c >= target) break;
    if (ABS(target - now_c) < window) {
      if (!stable_since) stable_since = now | 1;
      if (now - stable_since >= residency) break;
    }
    else
      stable_since = 0;

    if (ELAPSED(now, next_print)) {
      next_print = now + 1000UL;
      thermalManager.print_heater_states(active_extruder);
      SERIAL_EOL();
    }
    idle();
    gcode.reset_stepper_timeout();
  }
  xEventGroupClearBits(sm2_handle->event_group, EVENT_GROUP_WAIT_FOR_HEATING);
  return true;
}

/**
 * M104: Set hot end temperature. S0 without T switches all nozzles off
 */
void GcodeSuite::M104() {

  if (DEBUGGING(DRYRUN)) return;

  // M104 S0 without T: all nozzles off (T0..T3), the bed is not changed
  if (!parser.seen('T') && parser.seenval('S') && parser.value_celsius() <= 0) {
    HOTEND_LOOP() thermalManager.setTargetHotend(0, e);
    dual_extruder_b.HeatersOff();
    #if ENABLED(PRINTJOB_TIMER_AUTOSTART)
      print_job_timer.stop();
    #endif
    #if ENABLED(AUTOTEMP)
      planner.autotemp_M104_M109();
    #endif
    return;
  }

  if (head_b_heater(false)) return;

  #if ENABLED(MIXING_EXTRUDER) && MIXING_VIRTUAL_TOOLS > 1
    constexpr int8_t target_extruder = 0;
  #else
    const int8_t target_extruder = get_target_extruder_from_command();
    if (target_extruder < 0) return;
  #endif

  if (parser.seenval('S')) {
    const int16_t temp = parser.value_celsius();
    #if ENABLED(SINGLENOZZLE)
      singlenozzle_temp[target_extruder] = temp;
      if (target_extruder != active_extruder) return;
    #endif
    thermalManager.setTargetHotend(temp, target_extruder);

    #if ENABLED(DUAL_X_CARRIAGE)
      if (dxc_is_duplicating() && target_extruder == 0)
        thermalManager.setTargetHotend(temp ? temp + duplicate_extruder_temp_offset : 0, 1);
    #endif

    #if ENABLED(PRINTJOB_TIMER_AUTOSTART)
      /**
       * Stop the timer at the end of print. Start is managed by 'heat and wait' M109.
       * We use half EXTRUDE_MINTEMP here to allow nozzles to be put into hot
       * standby mode, for instance in a dual extruder setup, without affecting
       * the running print timer.
       */
      if (temp <= (EXTRUDE_MINTEMP) / 2) {
        print_job_timer.stop();
      }
    #endif
  }

  #if ENABLED(AUTOTEMP)
    planner.autotemp_M104_M109();
  #endif
}

/**
 * M109: Sxxx Wait for extruder(s) to reach temperature. Waits only when heating.
 *       Rxxx Wait for extruder(s) to reach temperature. Waits when heating and cooling.
 */
void GcodeSuite::M109() {

  if (DEBUGGING(DRYRUN)) return;
  if (head_b_heater(true)) return;

  #if ENABLED(MIXING_EXTRUDER) && MIXING_VIRTUAL_TOOLS > 1
    constexpr int8_t target_extruder = 0;
  #else
    const int8_t target_extruder = get_target_extruder_from_command();
    if (target_extruder < 0) return;
  #endif

  const bool no_wait_for_cooling = parser.seenval('S'),
             set_temp = no_wait_for_cooling || parser.seenval('R');
  if (set_temp) {
    const int16_t temp = parser.value_celsius();
    #if ENABLED(SINGLENOZZLE)
      singlenozzle_temp[target_extruder] = temp;
      if (target_extruder != active_extruder) return;
    #endif
    thermalManager.setTargetHotend(temp, target_extruder);

    #if ENABLED(DUAL_X_CARRIAGE)
      if (dxc_is_duplicating() && target_extruder == 0)
        thermalManager.setTargetHotend(temp ? temp + duplicate_extruder_temp_offset : 0, 1);
    #endif

    #if ENABLED(PRINTJOB_TIMER_AUTOSTART)
      /**
       * Use half EXTRUDE_MINTEMP to allow nozzles to be put into hot
       * standby mode, (e.g., in a dual extruder setup) without affecting
       * the running print timer.
       */
      if (parser.value_celsius() <= (EXTRUDE_MINTEMP) / 2) {
        print_job_timer.stop();
      }
      else
        print_job_timer.start();
    #endif

    #if EITHER(ULTRA_LCD, EXTENSIBLE_UI)
      if (thermalManager.isHeatingHotend(target_extruder) || !no_wait_for_cooling)
        thermalManager.set_heating_message(target_extruder);
    #endif
  }

  #if ENABLED(AUTOTEMP)
    planner.autotemp_M104_M109();
  #endif

  if (set_temp) {
    #if ENABLED(ENABLE_CUSTOM_M109_PARAM)
      uint32_t  temp_residency_time = TEMP_RESIDENCY_TIME;
      int16_t temp_windown = TEMP_WINDOW;
      int16_t temp_hysteresis = TEMP_HYSTERESIS;
      if (parser.seen('C')) {
        if (parser.has_value()) {
          // If M109 has parameter 'C', temp_windown and temp_hysteresiss will both change
          temp_hysteresis = temp_windown = (int16_t)parser.value_int();
        }
      }
      temp_residency_time = parser.ulongval('W', TEMP_RESIDENCY_TIME);

      // parameter detection to prevent waiting after heating cannot be stopped
      NOLESS(temp_windown, 1);
      NOLESS(temp_hysteresis, 1);
      NOLESS(temp_residency_time, (uint32_t)0);
      (void)thermalManager.wait_for_hotend(target_extruder, no_wait_for_cooling, \
                                           temp_windown, temp_hysteresis, temp_residency_time);
    #else
      (void)thermalManager.wait_for_hotend(target_extruder, no_wait_for_cooling);
    #endif
  }
}
