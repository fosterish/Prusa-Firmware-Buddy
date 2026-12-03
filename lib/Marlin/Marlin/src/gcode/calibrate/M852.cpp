/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2019 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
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

#if ENABLED(SKEW_CORRECTION_GCODE)

#include "../gcode.h"
#include "../../module/motion.h"
#include "../../module/planner.h"

/**
 * M852: Get or set the machine skew factors. Reports current values with no arguments.
 *
 *  S[xy_factor] - Alias for 'I'
 *  I[xy_factor] - New XY skew factor
 *  J[xz_factor] - New XZ skew factor
 *  K[yz_factor] - New YZ skew factor
 */
void GcodeSuite::M852() {
  uint8_t ijk = 0, badval = 0;
  skew_factor_t new_skew_factor = planner.skew_factor;

  if (parser.seen('I') || parser.seen('S')) {
    ++ijk;
    const float value = parser.value_linear_units();
    if (WITHIN(value, SKEW_FACTOR_MIN, SKEW_FACTOR_MAX))
      new_skew_factor.xy = value;
    else
      ++badval;
  }

  #if ENABLED(SKEW_CORRECTION_FOR_Z)

    if (parser.seen('J')) {
      ++ijk;
      const float value = parser.value_linear_units();
      if (WITHIN(value, SKEW_FACTOR_MIN, SKEW_FACTOR_MAX))
        new_skew_factor.xz = value;
      else
        ++badval;
    }

    if (parser.seen('K')) {
      ++ijk;
      const float value = parser.value_linear_units();
      if (WITHIN(value, SKEW_FACTOR_MIN, SKEW_FACTOR_MAX))
        new_skew_factor.yz = value;
      else
        ++badval;
    }

  #endif

  if (badval)
    SERIAL_ECHOLNPGM(MSG_SKEW_MIN " " STRINGIFY(SKEW_FACTOR_MIN) " " MSG_SKEW_MAX " " STRINGIFY(SKEW_FACTOR_MAX));

  const bool changed = new_skew_factor.xy != planner.skew_factor.xy
    #if ENABLED(SKEW_CORRECTION_FOR_Z)
      || new_skew_factor.xz != planner.skew_factor.xz
      || new_skew_factor.yz != planner.skew_factor.yz
    #endif
    ;

  if (changed) {
    // The current position is derived from the stepper position, which must not be moving
    planner.synchronize();
    if (planner.draining()) {
      return;
    }

    planner.skew_factor.xy = new_skew_factor.xy;
    #if ENABLED(SKEW_CORRECTION_FOR_Z)
      planner.skew_factor.xz = new_skew_factor.xz;
      planner.skew_factor.yz = new_skew_factor.yz;
    #endif

    // When skew is changed the current position changes
    set_current_from_steppers_for_axis(ALL_AXES_ENUM);
    sync_plan_position();
    report_current_position();
  }

  if (!ijk) {
    SERIAL_ECHO_START();
    serialprintPGM(GET_TEXT(MSG_SKEW_FACTOR));
    SERIAL_ECHOPAIR_F(" XY: ", planner.skew_factor.xy, 6);
    #if ENABLED(SKEW_CORRECTION_FOR_Z)
      SERIAL_ECHOPAIR_F(" XZ: ", planner.skew_factor.xz, 6);
      SERIAL_ECHOPAIR_F(" YZ: ", planner.skew_factor.yz, 6);
    #endif
    SERIAL_EOL();
  }
}

#endif // SKEW_CORRECTION_GCODE
