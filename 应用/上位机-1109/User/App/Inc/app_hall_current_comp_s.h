#ifndef APP_HALL_CURRENT_COMP_S_H
#define APP_HALL_CURRENT_COMP_S_H
/* Small motor 1, node 1. Capture phase_hall_20261027_195657_010791.
 * Increase-only mean across five positions; reverse sweep held out.
 * Five measured levels + four redundant midpoint knots, NOT nine measured levels.
 * A/DRV1 -> Sin; B/DRV2 -> Cos. Subtract delta before normalization/atan2.
 * Simultaneous-current performance awaits online iq validation.
 */
static inline float APP_HallCurrentComp_S_CosDelta(float currentA)
{
    static const float x[9] = { -1.0502173375f, -0.7259641175f, -0.4017108976f, -0.2008554488f, 0.0000000000f, 0.1674456017f, 0.3348912033f, 0.6555896297f, 0.9762880560f };
    static const float y[9] = { -107.4217406261f, -79.0338321293f, -50.6459236326f, -25.3229618163f, 0.0000000000f, 23.3350705194f, 46.6701410389f, 66.6245270038f, 86.5789129687f };
    return APP_HallCurrentComp_Interpolate(currentA, x, y);
}

static inline float APP_HallCurrentComp_S_SinDelta(float currentA)
{
    static const float x[9] = { -1.0824064185f, -0.7471264350f, -0.4118464516f, -0.2059232258f, 0.0000000000f, 0.1834402235f, 0.3668804470f, 0.6882462109f, 1.0096119749f };
    static const float y[9] = { 81.1455796354f, 62.8813381493f, 44.6170966632f, 22.3085483316f, 0.0000000000f, -22.9611455108f, -45.9222910217f, -70.4514275886f, -94.9805641555f };
    return APP_HallCurrentComp_Interpolate(currentA, x, y);
}

#endif /* APP_HALL_CURRENT_COMP_S_H */
