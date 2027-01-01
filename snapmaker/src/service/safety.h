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
#ifndef SNAPMAKER_SAFETY_H_
#define SNAPMAKER_SAFETY_H_

#include <stdint.h>

#define SAFETY_LIFT_DEBOUNCE_MS     (500)     // the nozzle has to be out of place this long

#define SAFETY_BED_MINUTES_DEFAULT  (5)
#define SAFETY_BED_MINUTES_MAX      (60)
#define SAFETY_BED_MARGIN           (10.0f)   // C, only watched if further below the target
#define SAFETY_BED_RISE             (2.0f)    // C, which must be gained in the given time

/* Heating of the bed: if it is far below its target, it has to get warmer in the given
 * time. This also catches a thermistor that came off or a frozen reading.
 */
class BedHeatWatch {
  public:
    // returns true once if heating failed. minutes = 0: disabled
    bool Check(uint32_t now, float temp, int16_t target, uint8_t minutes);

  private:
    int16_t  target_ = 0;
    bool     watching_ = false;
    float    base_ = 0;
    uint32_t since_ = 0;
};

// settings: M3101, stored by M500
class SafetyService {
  public:
    // called every 10 ms by the heartbeat task
    void Process();

    // The dual extruder checks with its optocouplers if the selected nozzle is at its
    // height. head: 0, or 1 for a second dual extruder (not supported by this firmware)
    void OnNozzleState(uint8_t head, bool lifted);
    // The module forgets its last report when it moves the lift, so do we
    void ForgetNozzleState(uint8_t head);
    // the reports of this head count from now on
    void SelectHead(uint8_t head);
    // resuming makes no sense until the nozzle is back
    bool ResumeBlocked();

    void ResetSettings();

    uint8_t pause_on_lift = 1;
    uint8_t bed_minutes   = SAFETY_BED_MINUTES_DEFAULT;

  private:
    void UpdateFault();
    void CheckNozzle(uint32_t now);
    void CheckBed(uint32_t now);

    volatile bool lifted_[2] = {false, false};
    volatile uint8_t head_ = 0;
    bool     counting_ = false;
    uint32_t lifted_since_ = 0;
    uint32_t next_bed_check_ = 0;
    BedHeatWatch bed_watch_;
};

extern SafetyService safety;

#endif  // SNAPMAKER_SAFETY_H_
