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
#include "safety.h"

#include "../common/config.h"
#include "../common/debug.h"
#include "system.h"

// marlin headers
#include "src/Marlin.h"
#include "src/inc/MarlinConfig.h"
#include "src/module/motion.h"
#include "src/module/temperature.h"
#include "../module/toolhead_dualextruder_b.h"

SafetyService safety;


bool BedHeatWatch::Check(uint32_t now, float temp, int16_t target, uint8_t minutes) {
  if (target != target_) {
    target_ = target;
    watching_ = false;
  }

  if (minutes == 0 || target <= 0 || temp >= target - SAFETY_BED_MARGIN) {
    watching_ = false;
    return false;
  }

  // start, or it got warmer: next period
  if (!watching_ || temp >= base_ + SAFETY_BED_RISE) {
    watching_ = true;
    base_  = temp;
    since_ = now;
    return false;
  }

  if (now - since_ < minutes * 60000UL)
    return false;

  watching_ = false;
  return true;
}


void SafetyService::ResetSettings() {
  pause_on_lift = 1;
  bed_minutes   = SAFETY_BED_MINUTES_DEFAULT;
}


void SafetyService::UpdateFault() {
  const bool fault = systemservice.GetFaultFlag() & FAULT_FLAG_3DP2E_EXTRUDER_MISMATCH;
  if (lifted_[head_] && !fault)
    systemservice.ThrowException(EHOST_EXECUTOR, ETYPE_3DP2E_EXTRUDER_MISMATCH);
  else if (!lifted_[head_] && fault)
    systemservice.ClearException(EHOST_EXECUTOR, ETYPE_3DP2E_EXTRUDER_MISMATCH);
}


void SafetyService::OnNozzleState(uint8_t head, bool lifted) {
  lifted_[head] = lifted;
  UpdateFault();
}


void SafetyService::ForgetNozzleState(uint8_t head) {
  lifted_[head] = false;
  UpdateFault();
}


void SafetyService::SelectHead(uint8_t head) {
  head_ = head;
  UpdateFault();
}


bool SafetyService::ResumeBlocked() {
  return pause_on_lift && lifted_[head_];
}


void SafetyService::CheckNozzle(uint32_t now) {
  if (!pause_on_lift || !lifted_[head_] || systemservice.GetCurrentStatus() != SYSTAT_WORK ||
      systemservice.tool_changing || dual_extruder_b.IsBusy()) {
    counting_ = false;
    return;
  }

  if (!counting_) {
    counting_ = true;
    lifted_since_ = now;
    return;
  }

  if (now - lifted_since_ < SAFETY_LIFT_DEBOUNCE_MS)
    return;
  counting_ = false;

  SERIAL_ERROR_START();
  SERIAL_ECHOLNPAIR("nozzle was pushed up, print paused: T", (int)(head_ * 2 + active_extruder));
  // The touchscreen finds the reason of the pause in the last reported fault flags. Repeat
  // them, the first report may be long ago. It is told about the pause in CallbackPostQS().
  systemservice.SendException(systemservice.GetFaultFlag());
  systemservice.PauseTrigger(TRIGGER_SOURCE_EXCEPTION);
}


void SafetyService::CheckBed(uint32_t now) {
  const int16_t target = thermalManager.degTargetBed();

  if ((int32_t)(now - next_bed_check_) < 0)
    return;
  next_bed_check_ = now + 1000;

  if (!bed_watch_.Check(now, thermalManager.degBed(), target, bed_minutes))
    return;

  SERIAL_ERROR_START();
  SERIAL_ECHOPAIR("bed does not get warmer, heating stopped: ", thermalManager.degBed());
  SERIAL_ECHOLNPAIR(" / ", (int)target);
  thermalManager.setTargetBed(0);           // whatever toolhead is mounted
  systemservice.ThrowException(EHOST_BED, ETYPE_HEAT_FAIL);
}


void SafetyService::Process() {
  const uint32_t now = millis();
  CheckNozzle(now);
  CheckBed(now);
}
