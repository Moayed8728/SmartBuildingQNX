/*
 * electrical_load_estimator.h -- "electrical load estimator" block of the case
 * study [CS Fig.2, Sec.II-C, Sec.III]: decision-tree regressor (max depth 5)
 * with inputs time index, temperature, humidity, current load and past load,
 * trained on x = 15 days within +/- y = 2 h, iterated for multi-step forecasts.
 */
#ifndef SB_ELECTRICAL_LOAD_ESTIMATOR_H
#define SB_ELECTRICAL_LOAD_ESTIMATOR_H
#include "case_study.hpp"

void ele_train(int now_step);
/* Forecast P^load for the 96 horizon steps starting from the current frame. */
void ele_forecast(int now_step, double h0, float t_out, float rh, float p_load_now,
                  double out_kw[CS_HORIZON_STEPS]);
int  ele_training_samples(void);

#endif
