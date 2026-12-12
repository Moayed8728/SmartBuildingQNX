/*
 * sb_proto.h -- message formats exchanged over QNX native IPC.
 * The first 16 bits of every message are 'type' (> _IO_MAX) so the broker
 * can tell application messages apart from the _IO_CONNECT that name_open()
 * sends, exactly as in the QNX name_attach() programming pattern.
 */
#ifndef SB_PROTO_H
#define SB_PROTO_H

#include <stdint.h>
#include "case_study.hpp"
#include "sb_crypto.hpp"
#include "sb_os.hpp"
#ifdef __QNXNTO__
#include <sys/siginfo.h>
#endif

enum {
    SB_MT_TELEMETRY       = 0x1101,  /* edge  -> broker : signed sensor frame + actuator state */
    SB_MT_FETCH_TELEMETRY = 0x1102,  /* telem -> broker : latest validated frame             */
    SB_MT_SUBSCRIBE       = 0x1103,  /* any   -> broker : register MsgDeliverEvent sigevent  */
    SB_MT_POST_COMMAND    = 0x1104,  /* harness -> broker : fault-injection command          */
    SB_MT_FETCH_COMMAND   = 0x1105,  /* edge  -> broker : pull pending command               */
    SB_MT_STATS           = 0x1106   /* telem/harness -> broker : security statistics        */
};
enum { SB_TOPIC_TELEMETRY = 1, SB_TOPIC_COMMANDS = 2 };
enum { SB_CMD_NONE = 0, SB_CMD_FAULT_ARM_OC = 1 };

enum sb_status {
    SB_ST_OK = 0, SB_ST_BAD_TYPE, SB_ST_BAD_ROLE, SB_ST_BAD_MAC, SB_ST_REPLAY,
    SB_ST_SPOOF, SB_ST_FORBIDDEN, SB_ST_RANGE, SB_ST_PHYSICS, SB_ST_EMPTY,
    SB_ST_COUNT
};
const char *sb_status_name(int st);

/* One sensor frame = everything the case study measures [CS Sec.I, II-A, III],
 * grouped by the devices of the supporting article [CA Sec.5.1, Figs.3-4]:
 * multi-sensor (T, RH, CO2), occupancy sensor, multi-meter (power), plus the
 * battery BMS and the external feeds (weather API, JEPX). */
typedef struct {
    uint32_t seq;
    uint32_t fault_mask;          /* bit z: zone z temperature sensor flagged faulty */
    double   t_sim_h;           /* simulated time of day in hours since day 0 00:00 */
    float t_in[CS_ZONES];         /* multi-sensor: T^in_{t,z}        [CS Eq.(5),(10)] [CA Fig.3] */
    float rh[CS_ZONES];           /* PAPER: phi / \u03c6(k), Carli Eqs.(8)-(13), relative humidity (%).
                                  * Existing on-wire `rh` retained for broker ABI; NOT the C++ name phi. */
    float co2_ppm[CS_ZONES];      /* multi-sensor: CO2               [CA Sec.3.1, Fig.5] */
    float pmv[CS_ZONES];          /* PAPER: PMV_prime / PMV'(k), Carli Eq.(13), *derived* comfort.
                                  * Watari's PMV_{t,z} is estimated differently [CS Eq.(10)]. */
    uint8_t occ[CS_ZONES];        /* occupancy sensor: O_{t,z}       [CS Eq.(12)] [CA Fig.3] */
    float p_ac_kw[CS_ZONES];      /* multi-meter: P^AC_{t,z}         [CS Eq.(1),(7)] [CA Fig.4] */
    float p_load_kw;              /* P^load base load meter          [Eq.(1)]         */
    float p_pv_kw;                /* P^pv PV inverter                [Eq.(1)]         */
    float p_grid_kw;              /* P^grid utility meter            [Eq.(1)]         */
    float p_bat_kw;               /* PAPER: P_t^bat Watari Eqs.(1),(4), kW; simulation uses sign convention */
    float i_bat_a;                /* I^bat terminal current          [Eq.(2)]         */
    float v_bat_v;                /* V^bat terminal voltage          [Eq.(3)]         */
    float soc;                    /* SOC from coulomb counting       [Eq.(2)]         */
    float t_out_c;                /* PAPER: T_t^out Watari Eq.(5), degC; JMA weather input (not physical sensor) */
    float price;                  /* PAPER: xi_t Watari Eq.(8), JPY/kWh from simulated JEPX feed */
    uint8_t contactor_open;
    uint8_t pad[3];
} sb_frame;

typedef struct {                  /* actuator state published for the dashboard */
    float u[CS_ZONES];            /* u_{t,z} 0..1                    [Eq.(7)]         */
    float t_set[CS_ZONES], t_lo[CS_ZONES], t_hi[CS_ZONES];  /* [Eq.(10),(13)] */
    float p_bat_cmd_kw;
    uint8_t trip, source, pad[2];
    float cost_jpy, peak_kw, grid_kwh, avg_ppd;
    uint32_t plan_seq;
} sb_ctrl_view;

typedef struct { sb_frame f; sb_ctrl_view c; uint32_t alarms; uint32_t pad; } sb_telemetry;
typedef struct { uint32_t kind; uint32_t param_ms; uint32_t id; uint32_t pad; } sb_command;
typedef struct {
    uint32_t topic; uint32_t pad;
#ifdef __QNXNTO__
    struct sigevent ev;          /* registered with MsgRegisterEvent() */
#endif
    char path[108];              /* POSIX fallback notify socket */
} sb_subscribe;
typedef struct {
    uint32_t count[SB_ST_COUNT];
    uint32_t disconnects, events_delivered, clients, pad;
    int32_t  served_prio[5];     /* QNX client-driven priority observed per role */
    float    max_service_ms;
} sb_broker_stats;

typedef union { sb_telemetry tel; sb_command cmd; sb_subscribe sub; sb_broker_stats st; } sb_payload;

typedef struct {
    uint16_t type, subtype;
    uint32_t role, counter, pad;
    uint8_t  mac[32];
    sb_payload u;
} sb_msg;

typedef struct {
    int32_t  status;
    uint32_t counter;            /* echo of request counter */
    uint8_t  mac[32];            /* HMAC by broker key: mutual integrity */
    sb_payload u;
} sb_reply;

void sb_msg_init(sb_msg *m, uint16_t type, int role);
void sb_msg_sign(sb_msg *m, int role_key);                /* counter must be set */
int  sb_msg_verify(const sb_msg *m, int role_key);
void sb_reply_sign(sb_reply *r);
int  sb_reply_verify(const sb_reply *r);

/* Persistent client connection: QNX name_open() once, MsgSend() per request. */
typedef struct { int coid; int fd; uint32_t counter; int role; } sb_client;
int  sb_client_open(sb_client *c, const char *name, int role);
int  sb_client_call(sb_client *c, sb_msg *m, sb_reply *r);   /* signs with c->role, ++counter */
int  sb_client_call_raw(sb_client *c, const sb_msg *m, sb_reply *r); /* no signing (attacks) */
int  sb_client_subscribe(sb_client *c, int topic, sb_chan *notify, int prio);
void sb_client_close(sb_client *c);

/* Eq.(1) residual: P^grid + P^pv + P^bat - sum P^hvac - P^load */
double sb_eq1_residual(const sb_frame *f);

#endif
