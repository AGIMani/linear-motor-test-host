#ifndef __HALL_ANGLE_H__
#define __HALL_ANGLE_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#ifndef HALL_PI
#define HALL_PI                       (3.14159265f)
#endif

#ifndef HALL_ADC_ZERO_OFFSET_COUNTS
#define HALL_ADC_ZERO_OFFSET_COUNTS   (2048u)
#endif

/*
 * 标定：gElecAngleRad = -gHallAngleRad * gHallToElecScale + gElecAngleOffsetRad
 * 手动 PWM 模式下：给单相小占空比使转子微动，调 gElecAngleOffsetRad 使 gElecAngleRad
 * 与期望 dq 方向一致；定稿后写入 HALL_ELEC_ANGLE_OFFSET_RAD 或改回 APP_BOOT_MANUAL_PWM_CAL_MODE=0
 */
#ifndef HALL_ELEC_ANGLE_SCALE
#define HALL_ELEC_ANGLE_SCALE         (1.0f)
#endif

#define HALL_ELEC_ANGLE_OFFSET_RAD_L    (-1.72f) //小(0.13f) 中(2.92) 大 -0.01
#define HALL_ELEC_ANGLE_OFFSET_RAD_M  	(1.41f) //小(0.13f) 中(2.92) 大 -0.01
#define HALL_ELEC_ANGLE_OFFSET_RAD_S  	(1.20f)//(-1.34f) //小(0.13f) 中(2.92) 大 -0.01

#ifndef HALL_ELEC_ANGLE_OFFSET_RAD
#define HALL_ELEC_ANGLE_OFFSET_RAD    HALL_ELEC_ANGLE_OFFSET_RAD_M //小(0.13f) 中(2.92) 大 -0.01
#endif


#ifndef HALL_SIN_ZERO_OFFSET_COUNTS_M
/* Medium-1, 2026-10-28: normalization used to fit the medium H2/H4 profile.
 * Valid BootHall Flash parameters take precedence; read back before testing. */
#define HALL_SIN_ZERO_OFFSET_COUNTS_M   (2222.0f)
#endif
#ifndef HALL_COS_ZERO_OFFSET_COUNTS_M
#define HALL_COS_ZERO_OFFSET_COUNTS_M   (2205.0f)
#endif
#ifndef HALL_SIN_AMPLITUDE_COUNTS_M
#define HALL_SIN_AMPLITUDE_COUNTS_M     (326.0f)
#endif
#ifndef HALL_COS_AMPLITUDE_COUNTS_M
#define HALL_COS_AMPLITUDE_COUNTS_M    (379.0f)
#endif

#ifndef HALL_SIN_ZERO_OFFSET_COUNTS_L
/* Large-1, 2026-10-28: same normalization as active H2/H4 calibration.
 * Valid BootHall Flash parameters still take precedence at runtime. */
#define HALL_SIN_ZERO_OFFSET_COUNTS_L   (2075.5f)
#endif
#ifndef HALL_COS_ZERO_OFFSET_COUNTS_L
#define HALL_COS_ZERO_OFFSET_COUNTS_L   (2058.5f)
#endif
#ifndef HALL_SIN_AMPLITUDE_COUNTS_L
#define HALL_SIN_AMPLITUDE_COUNTS_L     (409.5f)
#endif
#ifndef HALL_COS_AMPLITUDE_COUNTS_L
#define HALL_COS_AMPLITUDE_COUNTS_L    (433.5f)
#endif

#if defined(APP_MOTOR_SIZE_S)
/* Small-1 H2/H4, 2026-10-28. Flash overrides these defaults. */
#ifndef HALL_SIN_ZERO_OFFSET_COUNTS_S
#define HALL_SIN_ZERO_OFFSET_COUNTS_S   (2194.0f)
#endif
#ifndef HALL_COS_ZERO_OFFSET_COUNTS_S
#define HALL_COS_ZERO_OFFSET_COUNTS_S   (2238.0f)
#endif
#ifndef HALL_SIN_AMPLITUDE_COUNTS_S
#define HALL_SIN_AMPLITUDE_COUNTS_S     (391.0f)
#endif
#ifndef HALL_COS_AMPLITUDE_COUNTS_S
#define HALL_COS_AMPLITUDE_COUNTS_S     (361.0f)
#endif
#else
/* Preserve standard large/medium images' historical small fallback. */
#ifndef HALL_SIN_ZERO_OFFSET_COUNTS_S
#define HALL_SIN_ZERO_OFFSET_COUNTS_S   (2191.0f)
#endif
#ifndef HALL_COS_ZERO_OFFSET_COUNTS_S
#define HALL_COS_ZERO_OFFSET_COUNTS_S   (2189.0f)
#endif
#ifndef HALL_SIN_AMPLITUDE_COUNTS_S
#define HALL_SIN_AMPLITUDE_COUNTS_S     (300.0f)
#endif
#ifndef HALL_COS_AMPLITUDE_COUNTS_S
#define HALL_COS_AMPLITUDE_COUNTS_S    (296.0f)
#endif
#endif

extern volatile uint8_t gHallParamsFromFlash;
extern volatile float gHallSinZeroOffserCount;
extern volatile float gHallCosZeroOffserCount;
extern volatile float gHallSinAmplitudeCounts;
extern volatile float gHallCosAmplitudeCounts;
extern volatile float gHallAngleRad;
extern volatile float gElecAngleRad;
extern volatile float gHallToElecScale;
extern volatile float gElecAngleOffsetRad;
/* Debug-only observations; original raw ADC telemetry is retained. */
extern volatile uint8_t gHallCurrentCompActive;
/* Selected current table: 0=bypass, 1=large, 2=medium candidate, 3=small candidate.
 * Selection is determined by motor size and compile switches, never by
 * writing this observation. Active additionally requires finite currents. */
extern volatile uint8_t gHallCurrentCompProfile;
extern volatile float gHallCurrentCompIaA;
extern volatile float gHallCurrentCompIbA;
extern volatile float gHallCosCurrentDeltaCounts;
extern volatile float gHallSinCurrentDeltaCounts;
extern volatile float gHallSinCompensatedCounts;
extern volatile float gHallCosUsedCounts;

void Hall_Angle_Init(void);
/* Driver order remains DRV1, DRV2; bench B=DRV1 -> Sin, A=DRV2 -> Cos.
 * Signed measured currents from the SAME ADC sequence.
 * Active flag means both inputs are finite and compensation is enabled.
 * Non-finite inputs bypass only their own channel. */
void Hall_Angle_UpdateFromRaw(uint16_t sinRaw, uint16_t cosRaw, float drv1CurrentA, float drv2CurrentA);
float Hall_Angle_WrapPmPi(float angleRad);
void Hall_Angle_Update(uint8_t motorScale);
#ifdef __cplusplus
}
#endif

#endif /* __HALL_ANGLE_H__ */
