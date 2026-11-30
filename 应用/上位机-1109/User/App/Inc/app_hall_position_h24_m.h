#ifndef __APP_HALL_POSITION_H24_M_H__
#define __APP_HALL_POSITION_H24_M_H__
/* Medium motor 1 (capture folder label), CAN node 2, 2026-10-28.
 * Capture: hall_step_20261028_155227_216549; 94 outbound points fit,
 * 94 return points held out in the same run.
 * Calibrated physical region: capture-relative -14..0 mm ONLY.
 * User-selected 14 mm travel; 39 end-region points outside target range.
 * Last included target: -13.95 mm (0.15 mm grid).
 * This coefficient selection does not enforce a hardware travel limit.
 * Requires Sin offset/amplitude 2222/326, Cos 2205/379.
 * Truth = measured magnetic_relative_mm, same sign as raw A/B position.
 * phi = original atan2 phase BEFORE the standard A/B tracking negation.
 * x = C0 + C1*raw + A2*sin(2*phi) + B2*cos(2*phi)
 *                  + A4*sin(4*phi) + B4*cos(4*phi).
 * Reproduce: tools/fit_medium1_position_h24.py --write --lower-mm -14
 * Report: analysis/medium1_position_h24_155227_14mm_20261028/analysis.json
 * Standard A/B medium motors share this profile; other assemblies require
 * their own calibration. Historical profiles remain in calibration_profiles.
 */
#ifndef APP_HALL_POSITION_H24_M_ENABLE
#define APP_HALL_POSITION_H24_M_ENABLE (1u)
#endif
#define HALL_POSITION_H24_M_C0_MM (0.0319273204956f)
#define HALL_POSITION_H24_M_C1 (0.809699394673f)
#define HALL_POSITION_H24_M_A2_MM (-0.11516167187f)
#define HALL_POSITION_H24_M_B2_MM (0.073873472893f)
#define HALL_POSITION_H24_M_A4_MM (0.23216908288f)
#define HALL_POSITION_H24_M_B4_MM (0.127140300746f)

#endif
