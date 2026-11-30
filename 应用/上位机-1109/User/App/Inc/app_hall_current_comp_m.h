#ifndef APP_HALL_CURRENT_COMP_M_H
#define APP_HALL_CURRENT_COMP_M_H
/* MEDIUM motor 1 candidate, node 2; enabled for bench validation in dispatcher.
 * Capture: phase_hall_20261027_192546_984734, six stable positions.
 * Source: tools/reports/medium_motor1_9point_20261027/analysis.json
 * Seven measured levels plus two redundant half-current interpolations.
 * Increase-only fit, per-position/phase zero baseline, no cross terms.
 * Bench A=DRV2 -> Cos, B=DRV1 -> Sin. Opposite response sign to large.
 * Hardware, simultaneous-current and dynamic performance unverified.
 */
static inline float APP_HallCurrentComp_M_CosDelta(float currentA)
{
    static const float x[9] = { -1.7048047003f, -0.9401086008f, -0.3613579785f, -0.1806789892f, 0.0000000000f, 0.1307892089f, 0.2615784178f, 0.8781440138f, 1.6145517601f };
    static const float y[9] = { -115.6737472767f, -72.1944444444f, -34.4322612086f, -17.2161306043f, 0.0000000000f, 16.2663972022f, 32.5327944043f, 67.3898635478f, 118.9166666667f };
    return APP_HallCurrentComp_Interpolate(currentA, x, y);
}

static inline float APP_HallCurrentComp_M_SinDelta(float currentA)
{
    static const float x[9] = { -1.7521807586f, -0.9771048226f, -0.3846182180f, -0.1923091090f, 0.0000000000f, 0.1406378040f, 0.2812756080f, 0.9032410979f, 1.6301921418f };
    static const float y[9] = { -119.1559454191f, -72.1189083821f, -33.7022417154f, -16.8511208577f, 0.0000000000f, 14.9451754386f, 29.8903508772f, 59.5695447770f, 80.0732212476f };
    return APP_HallCurrentComp_Interpolate(currentA, x, y);
}
#endif /* APP_HALL_CURRENT_COMP_M_H */
