#include "electrical_load_estimator.hpp"
#include "building_database.hpp"
#include "external_feeds.hpp"
#include <stdlib.h>
#include <string.h>

#define NF   5          /* time index, temperature, humidity, current load, past load */
#define MAXS 400

typedef struct { int leaf, feat; double thr, val; } dt_node;
static dt_node tree[64];                       /* depth 5 -> at most 63 nodes */
static double X[MAXS][NF], Y[MAXS];
static int nsamples, sort_feat;

static int cmp_idx(const void *a, const void *b) {
    const double xa = X[*(const int *)a][sort_feat], xb = X[*(const int *)b][sort_feat];
    return (xa > xb) - (xa < xb);
}

/* CART regression split on minimum squared error; static per-depth buffers
 * keep the real-time task free of malloc. */
static void build(int node, int *idx, int n, int depth) {
    double sum = 0; for (int i = 0; i < n; i++) sum += Y[idx[i]];
    tree[node].leaf = 1; tree[node].val = n ? sum / n : 0.0;
    if (depth >= CS_DT_MAX_DEPTH || n < 10 || 2 * node + 2 >= 64) return;
    double best = 1e300; int bf = -1; double bt = 0;
    static int tmp[MAXS];
    for (int f = 0; f < NF; f++) {
        memcpy(tmp, idx, n * sizeof(int));
        sort_feat = f;
        qsort(tmp, n, sizeof(int), cmp_idx);
        double ls = 0, lq = 0, ts = 0, tq = 0;
        for (int i = 0; i < n; i++) { ts += Y[tmp[i]]; tq += Y[tmp[i]] * Y[tmp[i]]; }
        for (int i = 0; i < n - 1; i++) {
            const double y = Y[tmp[i]]; ls += y; lq += y * y;
            if (i + 1 < 5 || n - i - 1 < 5) continue;
            if (X[tmp[i]][f] == X[tmp[i + 1]][f]) continue;
            const double nl = i + 1, nr = n - i - 1, rs = ts - ls, rq = tq - lq;
            const double sse = (lq - ls * ls / nl) + (rq - rs * rs / nr);
            if (sse < best) { best = sse; bf = f; bt = 0.5 * (X[tmp[i]][f] + X[tmp[i + 1]][f]); }
        }
    }
    if (bf < 0) return;
    static int pool[CS_DT_MAX_DEPTH + 1][2][MAXS];
    int *l = pool[depth][0], *r = pool[depth][1], nl = 0, nr = 0;
    for (int i = 0; i < n; i++) { if (X[idx[i]][bf] <= bt) l[nl++] = idx[i]; else r[nr++] = idx[i]; }
    tree[node].leaf = 0; tree[node].feat = bf; tree[node].thr = bt;
    build(2 * node + 1, l, nl, depth + 1);
    build(2 * node + 2, r, nr, depth + 1);
}

static double predict(const double *x) {
    int n = 0;
    while (!tree[n].leaf) n = x[tree[n].feat] <= tree[n].thr ? 2 * n + 1 : 2 * n + 2;
    return tree[n].val;
}

void ele_train(int now_step) {
    int n = 0;
    for (int d = 1; d <= CS_LOAD_WIN_DAYS && n < MAXS; d++)
        for (int off = -CS_LOAD_WIN_HOURS * 4; off <= CS_LOAD_WIN_HOURS * 4 && n < MAXS; off++) {
            const int s = now_step - d * CS_STEPS_PER_DAY + off;
            if (!db_has(s) || !db_has(s - 1) || !db_has(s + 1)) continue;
            X[n][0] = db_slot(s); X[n][1] = db_t_out(s); X[n][2] = db_rh(s);
            X[n][3] = db_p_load(s); X[n][4] = db_p_load(s - 1);
            Y[n] = db_p_load(s + 1);
            n++;
        }
    static int idx[MAXS];
    for (int i = 0; i < n; i++) idx[i] = i;
    memset(tree, 0, sizeof(tree));
    nsamples = n;
    build(0, idx, n, 0);
}

void ele_forecast(int now_step, double h0, float t_out, float rh, float p_load_now,
                  double out_kw[CS_HORIZON_STEPS]) {
    double x[NF] = { (double)db_slot(now_step), t_out, rh, p_load_now,
                     db_has(now_step - 1) ? db_p_load(now_step - 1) : p_load_now };
    for (int k = 0; k < CS_HORIZON_STEPS; k++) {          /* iterate the one-step model */
        const double pred = predict(x);
        out_kw[k] = pred;
        x[4] = x[3]; x[3] = pred;
        x[0] = db_slot(now_step + k + 1);
        x[1] = weather_api_outdoor_temp(h0 + (k + 1) * CS_DT_H);   /* weather forecast [CS Sec.II-B] */
    }
}

int ele_training_samples(void) { return nsamples; }
