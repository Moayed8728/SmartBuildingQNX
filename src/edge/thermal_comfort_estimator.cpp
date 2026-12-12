#include "thermal_comfort_estimator.hpp"
#include "building_database.hpp"
#include <math.h>

static float tset[CS_ZONES][CS_HORIZON_STEPS], tlo[CS_ZONES][CS_HORIZON_STEPS], thi[CS_ZONES][CS_HORIZON_STEPS];
static float slope[CS_ZONES];

void tce_update(int now_step) {
    for (int k = 0; k < CS_HORIZON_STEPS; k++) {
        const int shift = db_slot(now_step + k) - db_slot(now_step);
        for (int z = 0; z < CS_ZONES; z++) {
            double sx = 0, sy = 0, sxx = 0, sxy = 0; int n = 0;
            for (int d = 1; d <= CS_COMFORT_WIN_DAYS; d++) {
                for (int off = -CS_COMFORT_WIN_HOURS * 4; off <= CS_COMFORT_WIN_HOURS * 4; off++) {
                    const int s = now_step - d * CS_STEPS_PER_DAY + shift + off;
                    if (!db_has(s)) continue;
                    const double x = db_t_in(z, s), y = db_pmv(z, s);
                    sx += x; sy += y; sxx += x * x; sxy += x * y; n++;
                }
            }
            double th1 = CA_PMV_H1, th0 = -CA_PMV_H1 * CA_PMV_TL_C;   /* prior: [CA Eq.(13)] */
            const double den = n * sxx - sx * sx;
            if (n > 10 && fabs(den) > 1e-9) { th1 = (n * sxy - sx * sy) / den; th0 = (sy - th1 * sx) / n; }
            if (th1 < 0.05) th1 = 0.05;
            if (k == 0) slope[z] = (float)th1;
            tset[z][k] = (float)(-th0 / th1);                    /* PMV = 0    [CS Eq.(10)] */
            tlo[z][k]  = (float)((CA_PMV_MIN - th0) / th1);      /* PMV = -0.5 */
            thi[z][k]  = (float)((CA_PMV_MAX - th0) / th1);      /* PMV = +0.5 */
        }
    }
}

float tce_t_set(int z, int k)   { return tset[z][k]; }
float tce_t_lower(int z, int k) { return tlo[z][k]; }
float tce_t_upper(int z, int k) { return thi[z][k]; }
float tce_theta1(int z)         { return slope[z]; }
