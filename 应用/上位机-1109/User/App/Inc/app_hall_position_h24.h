#ifndef __APP_HALL_POSITION_H24_H__
#define __APP_HALL_POSITION_H24_H__
/* Large motor 1 (capture folder label), CAN node 3, 2026-10-28.
 * Capture: hall_step_20261028_104803_235218; 131 outbound points fit,
 * 130 return points held out. No samples excluded.
 * Requires Sin offset/amplitude 2075.5/409.5, Cos 2058.5/433.5.
 * Truth = measured magnetic_relative_mm, same sign as raw A/B position.
 * phi = original atan2 phase BEFORE the standard A/B tracking negation.
 * x = C0 + C1*raw + A2*sin(2*phi) + B2*cos(2*phi)
 *                  + A4*sin(4*phi) + B4*cos(4*phi).
 * Reproduce: tools/fit_large1_position_h24.py --write
 * Report: analysis/large1_position_h24_20261028/analysis.json
 * Standard A/B large motors share this profile; other assemblies require
 * their own calibration. Historical profiles remain in calibration_profiles.
 */
#ifndef APP_HALL_POSITION_H24_ENABLE
#define APP_HALL_POSITION_H24_ENABLE (1u)
#endif
#define HALL_POSITION_H24_C0_MM (-0.124805313558f)
#define HALL_POSITION_H24_C1 (0.955693757024f)
#define HALL_POSITION_H24_A2_MM (0.126357627077f)
#define HALL_POSITION_H24_B2_MM (-0.131032590913f)
#define HALL_POSITION_H24_A4_MM (0.0356066020861f)
#define HALL_POSITION_H24_B4_MM (0.00420628877165f)

#endif
