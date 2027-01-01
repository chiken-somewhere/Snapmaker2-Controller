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
#ifndef SNAPMAKER_TOOLHEAD_DUALEXTRUDER_B_H_
#define SNAPMAKER_TOOLHEAD_DUALEXTRUDER_B_H_

#include "module_base.h"
#include "can_host.h"

/* A second dual extruder ("head B") next to the stock one ("head A").
 *
 * T0/T1 are head A, T2/T3 are head B (T2 = left, T3 = right nozzle). Marlin still
 * knows two extruders: while head B is selected, active_extruder is the side of head B
 * and the E signals, temperatures, part fan and runout sensor are taken from head B.
 * Changing between the heads never moves X/Y, docking is up to the G-code.
 * M3100 is a low level test. With two heads the one on the toolhead port is head A. If both are
 * wired to that port (split cable), the one with the lower CAN id is head A.
 * A single head is always head A, also on an add-on port: the E signals are sent
 * to the port where it was found. M1029 is not needed and not changed.
 */
#define DUAL_B_SUB_INDEX          (1)
#define DUAL_B_MAX_TARGET_TEMP    (285)       // C, limit for the bench test (M3100 H)
#define DUAL_B_MAX_PRINT_TEMP     (285)       // C, limit for M104/M109 T2/T3, like T0/T1
#define DUAL_B_REPORT_TIMEOUT_MS  (3000)      // no temperature report -> fault
#define DUAL_B_RISE_PERIOD_MS     (30000)     // must gain DUAL_B_RISE_MIN in this time
#define DUAL_B_RISE_MIN           (20)        // 0.1 C
#define DUAL_B_NEAR_TARGET        (100)       // 0.1 C, target counts as reached
#define DUAL_B_DROP_MAX           (150)       // 0.1 C below target after it was reached
#define DUAL_B_DROP_PERIOD_MS     (20000)
#define DUAL_B_MIN_TEMP           (50)        // 0.1 C, below: sensor fault
#define DUAL_B_MAX_ON_TIME_MS     (600000UL)  // bench test: heaters off 10 min after last command

#define DUAL_ASSUMED_PORT         (PORT_8PIN_2)   // labelled add-on 1
// CAN id (see M3100) of the head with patched module firmware. If the ports of two
// heads cannot be measured, this one is head B on add-on 1 and the other one is
// head A on the toolhead port.
#define DUAL_B_HEAD_ID            (13636300UL)

// live Z offsets of T2/T3: last bytes of the 4 KB settings flash, behind the Marlin settings
#define DUAL_B_LIVE_Z_ADDR        (4096 - 32)
#define DUAL_B_OFFSET_ADDR        (4096 - 16)   // offset of T2

#define DUAL_MOTOR_NONE           (0xFF)
#define DUAL_MOTOR_NONE_ACK_MARK  (0xA5)

enum DualBFault : uint8_t {
  DUAL_B_FAULT_NONE,
  DUAL_B_FAULT_NO_REPORT,
  DUAL_B_FAULT_OVERTEMP,
  DUAL_B_FAULT_MINTEMP,
  DUAL_B_FAULT_NOT_HEATING,
  DUAL_B_FAULT_TEMP_DROP,
  DUAL_B_FAULT_CAN_SEND,
};

class ToolHeadDualExtruderB : public ModuleBase {
  public:
    ToolHeadDualExtruderB(ModuleDeviceID id) : ModuleBase(id) {}

    ErrCode Init(MAC_t &mac, uint8_t mac_index);
    void    OnRebind(uint8_t mac_index);
    void    Process();

    bool     IsOnline(uint8_t sub_index = 0) { return mac_index_ != MODULE_MAC_INDEX_INVALID; }
    uint32_t mac(uint8_t sub_index = 0) { return canhost.mac(mac_index_); }

    // print: called by M104/M109, otherwise bench test with time out
    ErrCode SetHeater(int16_t celsius, uint8_t e, bool print = false);
    int16_t Target(uint8_t e) { return target_[e]; }
    float   Temp(uint8_t e)   { return temp_[e] / 10.0f; }
    bool    FilamentPresent() { return filament_[side_] == 0 || filament_[side_] == 0xFF; }
    void    SetPartFans(uint8_t left, uint8_t right, uint8_t last_speed);
    void    SetPartFan(uint8_t speed) { SetPartFans(speed, speed, speed); }
    uint8_t PartFan(uint8_t side) { return part_fan_[side]; }

    // --- tools T2/T3 ---
    bool    IsActive() { return active_; }
    uint8_t ActiveTool() { return 2 + side_; }
    // -1 if the command does not address head B: T2/T3 or no T while head B is selected
    int8_t  ToolFromCommand();
    ErrCode SelectTool(uint8_t tool);         // tool 2 or 3
    ErrCode SelectHeadA(uint8_t tool);        // tool 0 or 1, from head B
    ErrCode GoHome();                         // lift of the right nozzle
    // for G28: forget the selection without any motion, returns the tool or -1
    int8_t  DropSelection();
    // T2: RAM, stored by M500. T3: written to head B at once, like T1 on head A
    ErrCode SetOffset(uint8_t tool, uint8_t axis, float value);
    // Quick swap heads sit at the same place: T2 = T0 unless M218 T2 says otherwise
    float   Offset(uint8_t tool, uint8_t axis) { return offset_left_[axis] + (tool == 3 ? offset_stored_[axis] : 0); }
    void    ReportOffsets();
    // live Z offset of T2/T3, follows T0/T1 until it is changed for the first time
    float   LiveZ(uint8_t side);
    ErrCode SetLiveZ(uint8_t side, float value);
    void    SaveLiveZ();
    void    SaveOffset();                     // T2, for M500
    bool    IsBusy() { return busy_; }        // tool change or Z correction running
    void    HeatersOff();
    bool    ClearFault();
    void    Report();
    // true: separate STEP/DIR/ENABLE lines, false: split cable
    bool    HasOwnPort() { return port_ != port_a_; }
    // 8 pin port (0 based) whose DIR line the module sees, PORT_8PIN_INVALID if none.
    // Ports of X, Y and Z are never touched.
    static uint8_t FindPort(MAC_t &mac);
    // FindPort(), but if no DIR line answers return 'assumed' (may be PORT_8PIN_INVALID)
    static uint8_t FindPortOrAssume(MAC_t &mac, uint8_t assumed);
    // port to assume for head A
    static uint8_t AssumedPortA(MAC_t &mac);
    static bool    IsHeadB(uint32_t mac) { return (mac & MODULE_MAC_ID_MASK) == DUAL_B_HEAD_ID; }
    static bool    head_b_present_;
    // print what FindPort() measured
    static void    ReportProbe();
    static uint8_t heads_found_;
    // remember the port of head A and send the E signals there
    static void    SetPortA(uint8_t port);
    static uint8_t PortA() { return port_a_; }
    static bool    IsAddonPort(uint8_t port);
    // route the Marlin E signals to head A (false) or to head B (true)
    void    RouteE(bool to_b);
    // end of M3100 E: give the E axis back to the active extruder of head A
    bool    ReleaseMotor();

    // motor: 0/1 or DUAL_MOTOR_NONE; sub_index 0 = head A, DUAL_B_SUB_INDEX = head B
    static ErrCode SwitchMotor(uint8_t sub_index, uint8_t motor);

    // CAN callbacks
    void OnTemperature(const uint8_t *data);
    void OnHotendType(const uint8_t *data);
    void OnFilament(const uint8_t *data);
    void OnProbe(const uint8_t *data);
    void OnHotendOffset(const uint8_t *data);
    void OnExtruderInfo(const uint8_t *data);

  private:
    ErrCode SendTargets();
    ErrCode SwitchSide(uint8_t side);
    void    ShiftFrame(const float *diff);
    void    LoadLiveZ();
    void    LoadOffset();
    void    MoveLiveZ(float distance);
    void    Request(func_id_t id);
    static void SetEPins(uint8_t port);
    static int8_t ReadDir(MAC_t &mac, uint8_t dir_pin, uint8_t level);
    void    Fault(DualBFault fault, uint8_t e);
    void    CheckHeater(uint8_t e, uint32_t now);
    void    NozzleFan();

    uint8_t           mac_index_ = MODULE_MAC_INDEX_INVALID;
    uint8_t           port_ = 0;
    volatile bool     active_ = false;
    volatile uint8_t  side_ = 0;
    uint8_t           side_a_ = 0;              // side of head A while head B is selected
    volatile bool     homed_ = false;
    volatile bool     patched_ = false;         // module firmware can disable both E drivers
    volatile bool     blocking_ = false;        // the module is moving its lift and does not report
    volatile bool     bench_ = false;           // heated by M3100
    float             offset_left_[3]  = {0, 0, 0};       // T2 relative to T0
    bool              offset_changed_  = false;           // T2, not stored yet
    volatile uint32_t offset_set_ms_   = 0;
    volatile float    offset_stored_[3] = {26, 0, -1.5};  // T3 relative to T2, stored in head B
    volatile uint8_t  offset_known_ = 0;
    static uint8_t    port_a_;
    volatile bool     motor_off_pending_ = false;
    volatile int16_t  temp_[2]   = {0, 0};      // 0.1 C
    volatile int16_t  target_[2] = {0, 0};      // C
    volatile uint32_t last_report_ = 0;
    volatile bool     has_report_ = false;
    volatile uint8_t  overtemp_ = 0;
    volatile uint8_t  hotend_type_[2] = {0xFF, 0xFF};
    volatile uint8_t  filament_[2] = {0xFF, 0xFF};
    volatile uint8_t  probe_[3] = {0xFF, 0xFF, 0xFF};
    volatile uint32_t last_cmd_ = 0;
    volatile bool     watch_restart_[2] = {false, false};
    bool              reached_[2] = {false, false};
    int16_t           watch_temp_[2] = {0, 0};
    uint32_t          watch_time_[2] = {0, 0};
    uint8_t           fan_speed_ = 0;           // heat break fan
    uint8_t           part_fan_[2] = {0, 0};
    float             live_z_[2] = {0, 0};
    uint8_t           live_z_set_ = 0;          // bit per side
    bool              live_z_changed_ = false;
    volatile bool     busy_ = false;
    float             live_z_applied_ = 0;      // included in the current Z position
    volatile DualBFault fault_ = DUAL_B_FAULT_NONE;
    uint32_t          last_check_ = 0;
};

extern ToolHeadDualExtruderB dual_extruder_b;

// used by Marlin where including this file is too much
extern volatile bool head_b_active;
int16_t head_b_temperature(uint8_t side, bool target);

#endif  // SNAPMAKER_TOOLHEAD_DUALEXTRUDER_B_H_
