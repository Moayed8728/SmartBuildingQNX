/*
 * building_database.h -- measurement history used by both estimators.
 * Case study: data "acquired from a database, sensors, and the Web" [CS Sec.II-B].
 * Supporting article: "database server that collects/forwards data from/to the
 * field and from/to the control unit" [CA Sec.3.1, Fig.1].
 * 16 days at the 15-min control resolution [CS Sec.III] (x = 15 days + today).
 */
#ifndef SB_BUILDING_DATABASE_H
#define SB_BUILDING_DATABASE_H
#include "case_study.hpp"

#define DB_STEPS (16 * CS_STEPS_PER_DAY)

void  db_init_history(double t_now_h);       /* synthetic stand-in for 15 measured days */
void  db_put(int step, float t_out, float rh, float p_load, const float *t_in, const float *pmv);
int   db_has(int step);
float db_t_out(int step);
float db_rh(int step);
float db_p_load(int step);
float db_t_in(int z, int step);
float db_pmv(int z, int step);
int   db_slot(int step);                     /* time index 0..95 within the day */
int   db_step_of(double h);                  /* 15-min step index of a time */

#endif
