#ifndef APP_HALL_CURRENT_COMP_H
#define APP_HALL_CURRENT_COMP_H
#include <math.h>
/* Shared A/B firmware: independent profiles selected in hall_angle.c.
 * Large: measured large-1 table. Medium: existing candidate ON for bench validation.
 * Small: independent candidate in dedicated _S builds, pending iq validation.
 * No new Flash partition or CAN command. _S builds bypass L/M profiles.
 */
#ifndef APP_HALL_CURRENT_COMP_ENABLE
#define APP_HALL_CURRENT_COMP_ENABLE (1u)
#endif
#ifndef APP_HALL_CURRENT_COMP_L_ENABLE
#define APP_HALL_CURRENT_COMP_L_ENABLE (1u)
#endif
#ifndef APP_HALL_CURRENT_COMP_M_ENABLE
#define APP_HALL_CURRENT_COMP_M_ENABLE (1u)
#endif
#ifndef APP_HALL_CURRENT_COMP_S_ENABLE
#define APP_HALL_CURRENT_COMP_S_ENABLE (1u)
#endif

/* Shared kernel only; the two motor sizes own separate current/delta knots.
 * Interpolate within the table and extrapolate along the end segments. */
/* Share one kernel instead of expanding it for all four phase tables.
 * Required by the shared 54 KiB slot; arithmetic and knots are unchanged.
 * ARMClang and the host GCC validator both support these attributes. */
static __attribute__((noinline, unused)) float APP_HallCurrentComp_Interpolate(float currentA,
                                                   const float x[9], const float y[9])
{
    unsigned int segment = 0u;
    float fraction;
    if (!isfinite(currentA)) return 0.0f;
    while ((segment < 7u) && (currentA > x[segment + 1u])) ++segment;
    fraction = (currentA - x[segment]) / (x[segment + 1u] - x[segment]);
    return y[segment] + fraction * (y[segment + 1u] - y[segment]);
}

#include "app_hall_current_comp_l.h"
#include "app_hall_current_comp_m.h"
#include "app_hall_current_comp_s.h"
#endif /* APP_HALL_CURRENT_COMP_H */
