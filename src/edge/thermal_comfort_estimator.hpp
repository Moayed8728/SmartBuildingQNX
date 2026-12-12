/*
 * thermal_comfort_estimator.h -- "thermal comfort estimator" block of the
 * case study [CS Fig.2, Sec.II-C, Eq.(10)]: least-squares fit
 * PMV = theta0 + theta1 * T^in over the past x = 15 days within +/- y = 3 h,
 * giving T^set (PMV = 0) and T^lower / T^upper (PMV = -/+0.5).
 * The comfort band matches P_min / P_max of the supporting article [CA Eq.(14)].
 */
#ifndef SB_THERMAL_COMFORT_ESTIMATOR_H
#define SB_THERMAL_COMFORT_ESTIMATOR_H
#include "case_study.hpp"

void  tce_update(int now_step);            /* fits all zones for the 96 horizon steps */
float tce_t_set(int z, int k);
float tce_t_lower(int z, int k);
float tce_t_upper(int z, int k);
float tce_theta1(int z);                   /* fitted slope, compare with h1 = 0.20 [CA Eq.(13)] */

#endif
