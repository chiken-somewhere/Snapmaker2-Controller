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
#ifndef SNAPMAKER_SWAP_POSITION_H_
#define SNAPMAKER_SWAP_POSITION_H_

#include <stdint.h>

#include "../common/error.h"

/* Where the machine moves to for swapping the toolhead by hand: M3102, stored by M500.
 *
 * It is kept in machine coordinates of the toolhead mount (without M206, workspace and
 * nozzle offset), so all toolheads and nozzles stop at the same place.
 */
class SwapPosition {
  public:
    // valid only if is_set, otherwise a default which depends on the machine size is used
    uint8_t is_set = 0;
    float   pos[3] = {0, 0, 0};

    void  Reset() { is_set = 0; }
    // machine coordinates, in the range of the axes
    float Get(uint8_t axis);
    // same values as the touchscreen shows in machine coordinates (G53) with the left nozzle
    float GetLogical(uint8_t axis);
    bool  SetLogical(uint8_t axis, float value);
    ErrCode Teach();
    ErrCode MoveTo();

  private:
    void Materialize();
};

extern SwapPosition swap_position;

#endif  // SNAPMAKER_SWAP_POSITION_H_
