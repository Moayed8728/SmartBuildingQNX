#include "building_database.hpp"
#include "external_feeds.hpp"
#include <math.h>
#include <string.h>

static struct {
    int   step_id[DB_STEPS];
    float t_out[DB_STEPS], rh[DB_STEPS], p_load[DB_STEPS];
    float t_in[CS_ZONES][DB_STEPS], pmv[CS_ZONES][DB_STEPS];
} D;

static int idx(int step) { int i = step % DB_STEPS; return i < 0 ? i + DB_STEPS : i; }
int db_slot(int step) { int s = step % CS_STEPS_PER_DAY; return s < 0 ? s + CS_STEPS_PER_DAY : s; }
int db_step_of(double h) { return (int)floor(h / CS_DT_H + 1e-9); }
int db_has(int step) { return D.step_id[idx(step)] == step; }
float db_t_out(int s) { return D.t_out[idx(s)]; }
float db_rh(int s) { return D.rh[idx(s)]; }
float db_p_load(int s) { return D.p_load[idx(s)]; }
float db_t_in(int z, int s) { return D.t_in[z][idx(s)]; }
float db_pmv(int z, int s) { return D.pmv[z][idx(s)]; }

void db_put(int step, float t_out, float rh, float p_load, const float *t_in, const float *pmv) {
    const int i = idx(step);
    D.step_id[i] = step; D.t_out[i] = t_out; D.rh[i] = rh; D.p_load[i] = p_load;
    for (int z = 0; z < CS_ZONES; z++) { D.t_in[z][i] = t_in[z]; D.pmv[z][i] = pmv[z]; }
}

/* The campus database of [CS Sec.III] is not available, so 15 days are
 * synthesised from the same feeds; PMV is what the multi-sensor computes with
 * the linearised model [CA Eq.(13)] plus measurement noise. Live frames are
 * appended every control step, so the window slides onto real SIL data. */
void db_init_history(double t_now_h) {
    memset(&D, 0, sizeof(D));
    for (int i = 0; i < DB_STEPS; i++) D.step_id[i] = -1000000;
    const int now = db_step_of(t_now_h);
    unsigned seed = 12345;
    for (int s = now - CS_COMFORT_WIN_DAYS * CS_STEPS_PER_DAY; s < now; s++) {
        const double h = s * CS_DT_H;
        float tin[CS_ZONES], pmv[CS_ZONES], rh = 0;
        for (int z = 0; z < CS_ZONES; z++) {
            seed = seed * 1103515245u + 12345u;
            tin[z] = (float)(19.0 + 8.0 * ((seed >> 8) & 0xFFFF) / 65535.0);
            seed = seed * 1103515245u + 12345u;
            const double r = indoor_rh_pct(z, h);
            pmv[z] = (float)(linearised_pmv(tin[z], r) + 0.06 * ((((seed >> 8) & 0xFFFF) / 65535.0) - 0.5));
            rh += (float)r;
        }
        db_put(s, (float)weather_api_outdoor_temp(h), rh / CS_ZONES, (float)base_load_kw(h), tin, pmv);
    }
}
