#ifndef APP_HALL_CURRENT_COMP_L_H
#define APP_HALL_CURRENT_COMP_L_H
/* LARGE motor 1 only: 2026-10-27, seven-position held-mover run, node 3.
 * Bench A=DRV2 -> Cos; bench B=DRV1 -> Sin. No cross-channel terms.
 * Source: tools/captures/电流对霍尔影响/大电机1/不同位置/1/电流影响霍尔/
 * phase_hall_20261027_153453_098410/points.csv.
 * Only increase rows train the profiles. For each position subtract that
 * phase's increase zero-current Hall value, then equally average seven
 * measured-current/delta pairs. Zero knot is exactly (0,0).
 * Selected CCR differences: -2781,-1855,-927,-463,0,463,927,1855,2781.
 * Inner segments interpolate; outer segments extend, never clamp.
 * Selected only for MOTOR_SIZE_L by app_hall_current_comp.h.
 */

/* Bench A, signed measured current in A, raw Hall delta in counts. */
static inline float APP_HallCurrentComp_L_CosDelta(float currentA)
{
    static const float x[9] = { -1.7221432152f, -0.9364444602f, -0.3508716152f, -0.1166700463f, 0.0000000000f, 0.1169439821f, 0.3569077216f, 0.9477334882f, 1.6922336481f };
    static const float y[9] = { 101.2660573001f, 63.8838517863f, 31.8650793651f, 14.6587301587f, 0.0000000000f, -15.1324635117f, -33.5116713352f, -70.6045751634f, -101.6666666667f };
    return APP_HallCurrentComp_Interpolate(currentA, x, y);
}

/* Bench B, signed measured current in A, raw Hall delta in counts. */
static inline float APP_HallCurrentComp_L_SinDelta(float currentA)
{
    static const float x[9] = { -1.7343369334f, -0.9557612497f, -0.3625051729f, -0.1216971415f, 0.0000000000f, 0.1226109606f, 0.3621171508f, 0.9548318467f, 1.6903879750f };
    static const float y[9] = { 81.7843137255f, 58.5849673203f, 29.5242272348f, 13.4668534080f, 0.0000000000f, -14.3855275444f, -32.4547735761f, -69.6125116713f, -108.7278736056f };
    return APP_HallCurrentComp_Interpolate(currentA, x, y);
}

#endif /* APP_HALL_CURRENT_COMP_L_H */
