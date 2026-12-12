/* Fast source-model tests. These do NOT replace a native QNX scheduling test. */
#include "building_model.hpp"
#include "external_feeds.hpp"
#include "sb_crypto.hpp"
#include "sb_os.hpp"
#include <cmath>
#include <cstdio>
#include <cstdlib>

static int checks=0;
#define CHECK(cond,desc) do { ++checks; if (!(cond)) { \
    std::fprintf(stderr,"FAIL %s at %s:%d\n",desc,__FILE__,__LINE__); \
    std::exit(1); } else std::printf("PASS %s\n",desc); } while (0)
static bool near(double a,double b,double e=1.e-9) { return std::fabs(a-b)<=e; }

int main() {
    CHECK(CS_ZONES == 10, "Watari Sec.III: ten controlled zones");
    CHECK(CA_FAN_COILS == 3, "Carli Sec.5.1: three FCUs");
    CHECK(CA_LAB_AREA_M2 == 36, "Carli Sec.5.1: 36m2 laboratory");
    CHECK(CA_J==120 && CA_DELTA_H_S==120, "Carli Sec.5.2: 2min sample, 120-step horizon");
    CHECK(CS_HORIZON_STEPS==96 && CS_DT_H==.25, "Watari 24h, 15min, 96 steps");
    CHECK(CA_ETA==.9 && CA_TAU_S==3600 && CA_W4==1000, "Carli published model parameters");
    CHECK(CS_BAT_CAPACITY_KWH==300 && CS_PV_RATED_KW==100, "Watari battery and PV capacities");
    CHECK(sb_crypto_selftest()==0, "HMAC SHA-256 selftest");
// M3: IPC authentication and message integrity
sb_msg request{};

sb_msg_init(&request, SB_MT_POST_COMMAND,
            SB_ROLE_HARNESS);

request.counter = 1;
request.u.cmd.kind = SB_CMD_FAULT_ARM_OC;
request.u.cmd.param_ms = 100;

sb_msg_sign(&request, SB_ROLE_HARNESS);

CHECK(sb_msg_verify(&request, SB_ROLE_HARNESS),
      "Valid command HMAC");

CHECK(!sb_msg_verify(&request, SB_ROLE_EDGE),
      "Wrong role key rejected");

sb_msg tampered = request;
tampered.u.cmd.param_ms = 200;

CHECK(!sb_msg_verify(&tampered, SB_ROLE_HARNESS),
      "Modified payload rejected");

tampered = request;
++tampered.counter;

CHECK(!sb_msg_verify(&tampered, SB_ROLE_HARNESS),
      "Modified counter rejected");

sb_reply reply{};
reply.status = SB_ST_OK;
reply.counter = request.counter;

sb_reply_sign(&reply);

CHECK(sb_reply_verify(&reply),
      "Valid broker reply HMAC");

reply.status = SB_ST_FORBIDDEN;

CHECK(!sb_reply_verify(&reply),
      "Modified reply rejected");
    constexpr int64_t t0=1000000;
    building_init(t0);
    float budget[CS_ZONES]; for (auto &v : budget) v=0.8f;
    building_set_hvac(budget,t0);
    building_state before{}; building_read(t0,&before);
    building_carli_local_tick(t0+133333);
    building_state after{}; building_read(t0+133333,&after);
    CHECK(after.carli_control_ticks==1,"Carli local MPC executes a control tick");
    CHECK(after.carli_phi>0 && after.carli_phi<1,"Carli phi is fraction in [0,1], not percent");
    CHECK(after.carli_psi>0 && std::isfinite(after.carli_psi),"Carli psi absolute humidity finite");
    CHECK(after.carli_u>=0 && after.carli_u<=0.8+1e-6,"Carli u(k) respects Watari zone-0 budget");
    CHECK(near(after.carli_u,after.carli_u_fcu[0]) &&
          near(after.carli_u_fcu[0],after.carli_u_fcu[1]) &&
          near(after.carli_u_fcu[1],after.carli_u_fcu[2]),
          "Carli scalar u(k) drives all three FCU actuators");
    double a=std::exp(-CA_DELTA_H_S/CA_TAU_S);
    double expected_T=a*before.carli_T+(1-a)*(after.t_out_c+CA_Q_F*after.carli_u);
    CHECK(near(after.carli_T,expected_T,1.e-8),"Carli thermal model Eq.(1) exact exponential step");
    CHECK(near(after.carli_E,CA_ETA*std::fabs(CA_Q_F)*after.carli_u),
          "Carli energy index E(k) Eq.(2)");
    CHECK(near(after.carli_PMV_prime,CA_PMV_H1*(after.carli_T-CA_PMV_TL_C)+
                      CA_PMV_H2*(after.carli_psi-CA_PMV_PSIL_GM3),1.e-8),
          "Carli linearized PMV' Eq.(13)");
    CHECK(near(after.t_in[0],after.carli_T),"Carli representative lab mapped only to Watari zone 0");
    double hvac=0; for (double p : after.p_ac_kw) hvac+=p;
    CHECK(near(after.p_grid_kw+after.p_pv_kw+after.p_bat_kw,hvac+after.p_load_kw,1.e-5),
          "Watari electrical power balance Eq.(1)");

    // M1: Environmental feeds and context validation
CHECK(near(pv_generation_kw(0.0), 0.0),
      "No PV at midnight");

CHECK(pv_generation_kw(12.0) > 0.0,
      "Positive PV at noon");

for (int h = 0; h < 24; ++h) {
    const double irradiance = weather_api_irradiance(h);

    CHECK(irradiance >= 0.0 && irradiance <= 1.0,
          "Irradiance range");

    CHECK(std::isfinite(weather_api_outdoor_temp(h)),
          "Finite outdoor temperature");

    CHECK(jepx_price(h) > 0.0,
          "Positive simulated electricity price");

    for (int z = 0; z < CS_ZONES; ++z) {
        const int occupied = occupancy_profile(z, h);
        const double humidity = indoor_rh_pct(z, h);

        CHECK(occupied == 0 || occupied == 1,
              "Binary occupancy");

        CHECK(humidity >= 0.0 && humidity <= 100.0,
              "Relative humidity range");
    }
}
    
    for (auto &v : budget) v=0.f;
    building_set_hvac(budget,t0+133333);
    building_carli_local_tick(t0+266666);
    building_read(t0+266666,&after);
    CHECK(near(after.carli_u,0.0),"Zero Watari HVAC budget implies zero Carli fan speed");
    building_set_hvac_zone(CA_LAB_ZONE,1.f,t0+266666);
    building_carli_local_tick(t0+399999);
    building_read(t0+399999,&after);
    CHECK(near(after.carli_u,1.0),"Urgent safety cooling override remains active through local tick");
    CHECK(after.carli_control_ticks==3,"All Carli 2-minute control ticks recorded");
// M2: Battery safety and contactor recovery tests
const int64_t fault_t = t0 + 500000;

building_set_bat_cmd(30.0, fault_t);
building_inject_overcurrent(fault_t, 100);

CHECK(building_fault_active(fault_t),
      "Battery fault is active after injection");

CHECK(building_abs_current_a(fault_t) > AS_BAT_IMAX_A,
      "Injected current exceeds battery safety threshold");

building_open_contactor(fault_t);

CHECK(building_contactor_open(),
      "Emergency contactor opens");

CHECK(near(building_abs_current_a(fault_t), 0.0),
      "Open contactor isolates battery current during fault");

building_set_bat_cmd(0.0, fault_t);

const int64_t recovery_t = fault_t + 101000;

CHECK(!building_fault_active(recovery_t),
      "Fault expires before recovery");

building_close_contactor(recovery_t);

CHECK(!building_contactor_open(),
      "Contactor can close after fault clears");

CHECK(near(building_abs_current_a(recovery_t), 0.0),
      "Battery remains at zero current after safe recovery");		
    std::printf("[PAPER_TESTS] passed=%d/%d\n",checks,checks);
    return 0;
}
