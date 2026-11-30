#ifndef __APP_HALL_POSITION_H24_S_H__
#define __APP_HALL_POSITION_H24_S_H__
/* Small motor 1, CAN node 1; 2026-10-28.
 * Capture hall_step_20261028_192433_451479: full 0..-12.30 mm target range.
 * 83 outbound points fit, 82 same-run return points held out; no exclusions.
 * All six coefficients free, outbound OLS as for L/M; no first-point constraint.
 * Requires Sin offset/amplitude 2194/391 and Cos 2238/361, pitch 13 mm.
 * phi is the original atan2 phase, with POSITIVE tracking in _S firmware.
 * x = C0+C1*raw+A2*sin(2*phi)+B2*cos(2*phi)+A4*sin(4*phi)+B4*cos(4*phi).
 * _S builds only, and only MOTOR_SIZE_S; other assemblies need validation.
 * Calibration region is not a firmware travel limit. Valid Flash parameters
 * override normalization defaults; read back before physical validation.
 * Reproduce: tools/fit_small1_position_h24_192433.py --write
 */
#ifndef APP_HALL_POSITION_H24_S_ENABLE
#define APP_HALL_POSITION_H24_S_ENABLE (1u)
#endif
#define HALL_POSITION_H24_S_C0_MM (-0.372034831519f)
#define HALL_POSITION_H24_S_C1 (0.889844000483f)
#define HALL_POSITION_H24_S_A2_MM (-0.0677403220974f)
#define HALL_POSITION_H24_S_B2_MM (0.0646129981858f)
#define HALL_POSITION_H24_S_A4_MM (-0.100810325231f)
#define HALL_POSITION_H24_S_B4_MM (0.120687055837f)

#endif
