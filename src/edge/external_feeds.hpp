/*
 * external_feeds.h -- data the controller receives from outside the building:
 * the weather-forecast provider API [CA Fig.1; CS Sec.II-B, Sec.III: JMA],
 * the electricity price feed [CS Sec.III: JEPX], room occupancy profiles
 * [CS Sec.III: "randomly generated for each room"], and the comfort model
 * used by the multi-sensor: Carli's linearised PMV [CA Eq.(13)].
 */
#ifndef SB_EXTERNAL_FEEDS_H
#define SB_EXTERNAL_FEEDS_H
#include "case_study.hpp"

double weather_api_outdoor_temp(double h);     /* T^out [CS Eq.(5)], JMA, Osaka August */
double weather_api_irradiance(double h);       /* 0..1, drives P^pv and solar Q^gain */
double pv_generation_kw(double h);             /* P^pv from weather data [CS Sec.III] */
double jepx_price(double h);                   /* xi_t, JPY/kWh [CS Eq.(8), Sec.III] */
int    occupancy_profile(int z, double h);     /* O_{t,z} [CS Eq.(12)]; mu(j) [CA Eq.(14)] */
double base_load_kw(double h);                 /* P^load lights and computers [CS Eq.(1)] */
double heat_gain_kw(int z, double h);          /* Q^gain solar + internal [CS Eq.(5)] */
double indoor_rh_pct(int z, double h);         /* relative humidity phi [CA Eq.(8)-(12)] */
double absolute_humidity_gm3(double t_c, double rh_pct);   /* psi [CA Eq.(9)-(12)] */
double linearised_pmv(double t_c, double rh_pct);          /* PMV' [CA Eq.(13)] */
double ppd_from_pmv(double pmv);               /* ISO 7730 PPD [CS Fig.6 metric] */

#endif
