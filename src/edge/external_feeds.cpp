#include "external_feeds.hpp"
#include <math.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static double hod(double h) { double x = fmod(h, 24.0); return x < 0 ? x + 24.0 : x; }
static uint32_t mix(uint32_t x) {
    x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16; return x;
}
static double hrand(uint32_t a, uint32_t b) { return (mix(a * 2654435761u ^ mix(b + 0x9e3779b9u)) & 0xFFFFFF) / 16777216.0; }
static int day_of(double h) { return (int)floor(h / 24.0) + 1000; }

double weather_api_outdoor_temp(double h) {
    /* Osaka, August 2019 [CS Sec.III]: daily min ~26 C, max ~34 C
     * (Carli's June profile in Bari peaks at 32 C [CA Fig.8]). */
    return 29.8 + 4.0 * cos(2.0 * M_PI * (hod(h) - 14.5) / 24.0) + 0.8 * sin(day_of(h) * 1.3);
}

double weather_api_irradiance(double h) {
    const double x = hod(h);
    if (x < 5.5 || x > 18.5) return 0.0;
    const double clear = pow(sin(M_PI * (x - 5.5) / 13.0), 1.2);
    const double cloud = 0.78 + 0.22 * hrand((uint32_t)day_of(h), (uint32_t)floor(x));
    return clear * cloud;
}

double pv_generation_kw(double h) { return CS_PV_RATED_KW * 0.95 * weather_api_irradiance(h); }

double jepx_price(double h) {
    /* JEPX day-ahead summer shape: afternoon and evening peaks [ASSUMPTION values] */
    const double x = hod(h);
    return 9.0 + 4.0 * exp(-pow((x - 14.0) / 3.0, 2)) + 7.0 * exp(-pow((x - 18.0) / 1.6, 2));
}

int occupancy_profile(int z, double h) {
    /* [CS Sec.III] "The occupancy profiles are randomly generated for each room."
     * Working window 8:00-19:00, lunch dip; Carli uses a 9:00-16:00 window [CA Sec.5.2]. */
    const double x = hod(h);
    double p = 0.05;
    if (x >= 8.0 && x < 12.0) p = 0.75;
    else if (x >= 12.0 && x < 13.0) p = 0.40;
    else if (x >= 13.0 && x < 19.0) p = 0.75;
    const uint32_t slot = (uint32_t)floor(h * 4.0 + 100000.0);
    return hrand((uint32_t)z + 17u, slot) < p;
}

double base_load_kw(double h) {
    /* Lights and computers of 3 buildings; with HVAC the weekday mean is
     * ~300 kW [CS Sec.III]. */
    const double x = hod(h);
    const double day = 1.0 / (1.0 + exp(-(x - 8.2) * 3.0)) - 1.0 / (1.0 + exp(-(x - 19.5) * 2.0));
    const double noise = 0.04 * (hrand((uint32_t)day_of(h), (uint32_t)floor(h * 4.0)) - 0.5);
    return (120.0 + 110.0 * day) * (1.0 + noise);
}

double heat_gain_kw(int z, double h) {
    return (occupancy_profile(z, h) ? AS_INTERNAL_GAIN_KW : 0.8) + AS_SOLAR_GAIN_KW * weather_api_irradiance(h);
}

double indoor_rh_pct(int z, double h) { return 52.0 + 6.0 * cos(2.0 * M_PI * (hod(h) - 5.0) / 24.0) + z * 0.5; }

double absolute_humidity_gm3(double t_c, double rh_pct) {
    /* Murray saturation pressure (hPa) [CA Eq.(11)], partial pressure [CA Eq.(8)],
     * ideal-gas conversion to g/m3 (equivalent to [CA Eq.(9)-(12)]). */
    const double pvsat = 6.11 * pow(10.0, 7.5 * t_c / (237.7 + t_c));
    const double pv = rh_pct / 100.0 * pvsat;
    return 216.7 * pv / (t_c + 273.15);
}

double linearised_pmv(double t_c, double rh_pct) {
    /* PMV' = h1 (T - T_L) + h2 (psi - psi_L), h1 = 0.20, h2 = 0.03,
     * T_L = 21.4 C, psi_L = 10 g/m3 [CA Eq.(13)]. */
    return CA_PMV_H1 * (t_c - CA_PMV_TL_C) + CA_PMV_H2 * (absolute_humidity_gm3(t_c, rh_pct) - CA_PMV_PSIL_GM3);
}

double ppd_from_pmv(double pmv) { return 100.0 - 95.0 * exp(-0.03353 * pow(pmv, 4) - 0.2179 * pmv * pmv); }
