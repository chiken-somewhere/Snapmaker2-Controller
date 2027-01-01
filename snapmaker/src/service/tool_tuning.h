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
#ifndef SNAPMAKER_TOOL_TUNING_H_
#define SNAPMAKER_TOOL_TUNING_H_

#include <stdint.h>

#define TOOL_TUNING_MAX_TOOLS     (4)
#define TOOL_TUNING_REPORT_SIZE   (3 + TOOL_TUNING_MAX_TOOLS * 11)

/* Speed (M220) and flow (M221) of each nozzle of the dual extruder (T0/T1) and of
 * the second one (T2/T3), in percent.
 *
 * M220 S80      all nozzles
 * M220 T1 S80   one nozzle, used as soon as it is selected
 */
class ToolTuning {
  public:
    uint8_t Count();
    uint8_t Selected();
    int16_t Speed(uint8_t tool);
    int16_t Flow(uint8_t tool);
    void    SetSpeed(int16_t percent, int8_t tool = -1);    // -1: all
    void    SetFlow(int16_t percent, uint8_t tool);
    void    ApplySpeed();                                   // after a tool change
    void    ResetSpeed() { SetSpeed(100); }
    void    Report();
    // for the touchscreen: version, number of tools, selected tool, then for each tool
    // temperature, target, part fan, live Z (um), speed, flow. Returns the number of bytes
    uint8_t Write(uint8_t *buff);

    // for the planner, which only knows two extruders
    float   FlowFactorB(uint8_t side) { return flow_b_[side & 1] * 0.01f; }

  private:
    int16_t speed_b_[2] = {100, 100};
    int16_t flow_b_[2]  = {100, 100};
};

extern ToolTuning tool_tuning;

#endif  // #ifndef SNAPMAKER_TOOL_TUNING_H_
