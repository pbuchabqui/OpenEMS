#pragma once

#include <cstdint>

#include "engine/table3d.h"
#include "engine/engine_config.h"

namespace ems::engine {

constexpr uint8_t kCorrectionTableSize    = 8u;
constexpr uint8_t kIgnitionDwellTableSize = 8u;
constexpr uint8_t kDwellRpmCorrSize       = 4u;  // pontos do eixo RPM para correcção de dwell
constexpr uint8_t kLambdaDelayTableSize   = 3u;
constexpr uint8_t kAeRateTableSize        = 4u;

extern uint8_t ve_table[kTableAxisSize][kTableAxisSize];
extern int16_t lambda_target_table_x1000[kTableAxisSize][kTableAxisSize];
extern int8_t spark_table[kTableAxisSize][kTableAxisSize];

extern int16_t clt_corr_axis_x10[kCorrectionTableSize];
extern uint16_t clt_corr_x256[kCorrectionTableSize];

// Margem de proteção calibrável (ex.: anti-detonação em IAT alto) — NÃO é
// compensação de densidade do ar, que agora é física pura via
// corr_iat_density_q8() (fuel_calc.cpp), aplicada no cálculo base.
// Default é um placeholder conservador não calibrado — ver calibration.cpp.
extern int16_t iat_corr_axis_x10[kCorrectionTableSize];
extern uint16_t iat_corr_x256[kCorrectionTableSize];


extern uint16_t vbatt_corr_axis_mv[kCorrectionTableSize];
extern uint16_t injector_dead_time_us[kCorrectionTableSize];

// S-curve do injetor: correção não-linear de PW pequeno (bico não abre
// linearmente perto do tempo de dead-time). Eixo em µs de PW teórico,
// correção em Q8 (256 = 1.0×, sem correção — acima do último ponto do eixo).
extern uint16_t injector_scurve_pw_axis_us[kCorrectionTableSize];
extern uint16_t injector_scurve_corr_q8[kCorrectionTableSize];

// Compensação Δ-P: pressão de combustível nominal de calibração (bar × 1000).
// Fluxo do bico ∝ sqrt(ΔP); usada como referência quando o sensor de pressão
// real (sensors.fuel_press_bar_x1000) diverge desse nominal.
extern uint16_t fuel_press_nominal_bar_x1000;

extern int16_t ae_clt_corr_axis_x10[kCorrectionTableSize];
extern uint16_t ae_clt_sens[kCorrectionTableSize];
extern uint16_t ae_tpsdot_threshold_x10;
// Duração do taper AE em ms wall-clock (loop 2 ms). Offset page5 236 (u16).
// Load heurístico: raw≤64 → legado (ticks×2); raw>64 → já é ms.
// Default 16 ms (equiv. 8 ticks legados × 2 ms).
extern uint16_t ae_taper_ms;
extern uint16_t ae_max_pw_us;
extern uint16_t ae_tpsdot_axis_x10[kAeRateTableSize];
extern uint16_t ae_pw_adder_us[kAeRateTableSize];

extern int16_t xtau_clt_axis_x10[kCorrectionTableSize];
extern uint16_t xtau_x_fraction_q8[kCorrectionTableSize];
extern uint16_t xtau_tau_cycles[kCorrectionTableSize];

extern uint16_t crank_enter_rpm_x10;
extern uint16_t crank_exit_rpm_x10;
extern int16_t crank_spark_deg;
extern uint16_t crank_min_pw_us;
extern uint16_t crank_prime_tooth;
extern uint16_t crank_prime_max_pw_us;

// Injector 2-slope: breakpoint (µs de PW líquido) + razão small/main em Q8.
// 0 = desligado (linear puro). Ver calc_final_pw_us.
extern uint16_t inj_small_pulse_break_us;
extern uint8_t  inj_small_pulse_rate_q8;

// Spark-skip soft limiter: janela (RPM×10) antes do hard cut + ratio máximo
// Q8 (clampa a 128 = 50%). 0 = off. Ver engine/spark_skip.h.
extern uint16_t spark_skip_window_rpm_x10;
extern uint8_t  spark_skip_max_q8;

extern uint16_t dwell_vbatt_axis_mv[kIgnitionDwellTableSize];
extern uint16_t dwell_ms_x10_table[kIgnitionDwellTableSize];

// Correcção de dwell por RPM (MS42 §2.2.2.2.1 — IP_TD__VB__N_32).
// dwell_final = dwell_1d(V) × dwell_rpm_factor_q8(N) / 256
// Eixo em RPM (não ×10) para caber em uint16_t.
// Factor Q8: 256 = 1.0× (referência a ~4000 RPM).
//   Cranking (~500 RPM): 384 = 1.5× (mais tempo disponível → mais energia na bobina)
//   High RPM (~7000 RPM): 200 = 0.78× (evitar sobreposição entre ciclos)
extern uint16_t dwell_rpm_axis_rpm[kDwellRpmCorrSize];   // eixo em RPM (500, 1200, 4000, 7000)
extern uint16_t dwell_rpm_factor_q8[kDwellRpmCorrSize];  // factor multiplicativo Q8

// Multi-spark (MS42 §2.2.3) — sparks adicionais a baixo RPM para melhorar ignição.
// mspark_max_rpm_x10: RPM (×10) acima do qual multi-spark é desabilitado.
// Hard ceiling 1500 RPM — above this the dwell window is too short for extra sparks.
// mspark_count: número de sparks adicionais por ciclo (0=desabilitado, máx 3).
// mspark_dwell_pct: dwell entre sparks consecutivos, em % do dwell normal (tensão × RPM).
constexpr uint16_t kMsparkRpmCeilingX10 = 15000u;  // 1500 RPM absolute max gate
constexpr uint16_t kMsparkDwellPctMin = 25u;
constexpr uint16_t kMsparkDwellPctMax = 100u;
// Piso do dwell das faíscas extras a 12 V (ms ×10); acompanha a bateria pela tabela de dwell.
constexpr uint16_t kMsparkMinDwellMsX10At12V = 28u;
extern uint16_t mspark_max_rpm_x10;
extern uint8_t  mspark_count;
extern uint16_t mspark_dwell_pct;

extern uint32_t lambda_delay_rpm_axis_x10[kLambdaDelayTableSize];
extern uint32_t lambda_delay_load_axis_bar_x100[kLambdaDelayTableSize];
extern uint16_t lambda_delay_ms_table[kLambdaDelayTableSize][kLambdaDelayTableSize];

extern uint16_t idle_spark_tps_max_x10;
extern uint16_t idle_spark_map_max_bar_x100;
extern uint16_t idle_spark_rpm_min_x10;
extern uint16_t idle_spark_window_above_target_x10;
extern uint16_t idle_spark_deadband_rpm_x10;
extern uint16_t idle_spark_rpm_per_deg_x10;
extern int16_t idle_spark_retard_limit_deg;
extern int16_t idle_spark_advance_limit_deg;

extern uint16_t app1_raw_min;
extern uint16_t app1_raw_max;
extern uint16_t app2_raw_min;
extern uint16_t app2_raw_max;
extern uint16_t etb_tps1_raw_min;
extern uint16_t etb_tps1_raw_max;
extern uint16_t etb_tps2_raw_min;
extern uint16_t etb_tps2_raw_max;
extern uint16_t app_max_delta_pct_x10;
extern uint16_t etb_max_delta_pct_x10;
extern uint16_t etb_max_open_pct_x10_limp;
extern uint16_t etb_max_rate_pct_per_s;
extern uint16_t etb_idle_open_pct_x10;
extern uint16_t etb_kp_x10;
extern uint16_t etb_ki_x10;
extern uint16_t etb_kd_x10;   // Kd em milésimos de segundo (SEG-3; 40 → 0.040 s)
extern uint8_t  etb_cal_valid;
extern uint8_t  etb_harness_present;
// Pedal-to-throttle response maps: 4 modes × 10 points, units pct×10 (0–1000).
// Axis is fixed: pedal 0%,10%,...,90%,100%. Points[0]=0 and [9]=1000 are enforced.
extern uint16_t etb_pedal_map[4][10];
extern uint16_t tps_raw_min;   // TPS legado (cabo, PA4) — raw ADC em 0%/100%
extern uint16_t tps_raw_max;

// Boost target: 7 marchas (0=neutro/desconhecido, 1-6) × 8 pontos de RPM.
// Unidade: bar × 1000. Eixo RPM fixo (mesmo que kBoostRpmAxisX10 em auxiliaries).
extern uint16_t boost_target_bar_x1000[7][8];

// Trim por cilindro — índice = cilindro físico (0-based, kCylinderCount elementos).
// Fuel: ±% sobre o PW calculado.  Ign: ±° sobre o avanço calculado.
// Defaults zero = sem correção.
extern int8_t cyl_fuel_trim_pct[::ems::engine::cfg::kCylinderCount];
extern int8_t cyl_ign_trim_deg[::ems::engine::cfg::kCylinderCount];

// CMP dente único: janela de dentes do virabrequim onde a borda do sensor CMP
// é esperada. open=close=0 → validação desabilitada (usa só timing).
// Unidade: índice de dente (0 = primeiro após gap).
extern uint8_t cmp_window_open_tooth;
extern uint8_t cmp_window_close_tooth;

// Protecção de duty do injector (estilo FOME #215): acima de max_pct por
// mais de tol (×10 ms, 0 = default 300 ms) corta injecção até o duty pedido
// cair abaixo de 20%. max_pct = 0 desliga (default).
extern uint8_t inj_duty_max_pct;
extern uint8_t inj_duty_tol_ms10;

// DFCO: gate de MAP (só corta com vácuo real; bar×100, 0 = off) e inibição
// pós-troca de marcha (×10 ms, 0 = off) — evita corte/jerk durante a troca.
extern uint16_t decel_cut_map_max_bar_x100;
extern uint8_t  decel_cut_gear_inhibit_ms10;
// Soft ramp-in após saída do DFCO (ms wall-clock). 0 = off (PW pleno no 1º tick).
// page0 offset 259 (u16). Blob antigo = 0 → comportamento legado.
extern uint16_t decel_cut_ramp_ms;

// Knock: pico-a-pico mínimo de ruído de fundo por janela (counts ADC).
// EMA abaixo disto por muitas janelas = sensor morto/desligado (FOME #578).
// 0 = detecção desligada (default).
extern uint8_t knock_dead_min_p2p;

// MAP janela angular por cilindro (engine/map_window, estilo FOME #610).
// enable: 0=off (default), 1=medir (telemetria/balance; sem efeito no fuel
// por si só — ver use_for_fuel). open_deg: deslocamento (0-179°) da abertura
// da janela de cada cilindro sobre o TDC de admissão dele (default 0). len_deg:
// duração da janela (10-180°; default 180° = o evento de admissão inteiro).
extern uint8_t  map_window_enable;
extern uint16_t map_window_open_deg;
extern uint16_t map_window_len_deg;
// use_for_fuel: 0=off (default) — gate SEPARADO de enable, exige opt-in
// explícito. Com os defaults (open_deg=0, len_deg=180°) a janela não depende de
// calibração por motor (só do offset do gatilho, como a ignição), mas em
// transiente atrasa mais que o IIR do driver — ligar só com ondulação medida em
// motor que o justifique (ver AVISO em map_window.h e docs/fueling_system.md).
extern uint8_t  map_window_use_for_fuel;

// CKP: nº de dentes descartados após silêncio ≥ timeout de stall (arranque,
// stall, religação do sensor) antes de re-entrar no bootstrap do histórico —
// os primeiros pulsos podem ser transiente eléctrico (estilo FOME
// triggerSkipPulses). 0 = desligado (comportamento anterior).
extern uint8_t ckp_skip_pulses_after_gap;

extern uint8_t  xtau_autocal_enabled;
extern uint8_t  xtau_autocal_active;
extern int8_t   xtau_autocal_tau_delta[kCorrectionTableSize];

// IAT ignition correction (MS42 §2.2.4 — retardo por temperatura do ar)
extern int16_t iat_spark_axis_x10[kCorrectionTableSize];
extern int16_t iat_spark_corr_deg[kCorrectionTableSize];

// CLT ignition correction — aquecimento do catalisador (MS42 §2.2.4.2 / TI_CH)
extern int16_t clt_spark_axis_x10[kCorrectionTableSize];
extern int16_t clt_spark_corr_deg[kCorrectionTableSize];

// Anti-jerk ignition retard (MS42 §2.2.4 conforto na transmissão)
extern uint16_t antijerk_tpsdot_threshold_x10;
extern int16_t  antijerk_retard_deg;
extern uint8_t  antijerk_decay_x10ms;

// Limitador de RPM progressivo (MS42 §2.2.5 / PAT_INH_IV)
extern uint32_t rev_limit_rpm_x10;
extern uint32_t rev_limit_soft_window_x10;   // janela do corte de injeção (menor, ~200 RPM)

// ── Launch control (torque_manager) — page0 191-201 (layout v5+) ─────────────
// enable=0 off. When armed (APP ≥ arm): hold engine near launch_rpm via ETB cap.
// Disarm when APP drops below disarm. No clutch switch required (street-lite).
// Offsets: 191 en, 192-193 rpm_x10, 194-195 etb, 196-197 app_arm, 198-199 disarm,
//          200-201 hyst.
extern uint8_t  launch_enable;
extern uint16_t launch_rpm_x10;           // target hold RPM ×10 (default 4500)
extern uint16_t launch_etb_pct_x10;       // max ETB while active (default 60%)
extern uint16_t launch_app_arm_x10;       // APP to arm (default 20%)
extern uint16_t launch_app_disarm_x10;    // APP to disarm (default 5%)
extern uint16_t launch_rpm_hyst_x10;      // deadband around target (default 100=10 RPM)

// ── Traction control (torque_manager) — page0 202-215 (layout v5+) ───────────
// 202 en, 203 pad, 204-205 app_min, 206-207 rpm_min, 208-209 rpm_dot_thresh,
// 210-211 max_red, 212-213 spark_max, 214-215 rate.
// Slip priority: external API → CAN wheel vs vehicle (vehicle_inputs) → RPM-dot proxy.
extern uint8_t  tc_enable;
extern uint16_t tc_app_min_x10;           // min APP to intervene (default 30%)
extern uint16_t tc_rpm_min_x10;           // min RPM (default 2000)
// rpm_dot in rpm_x10 per second: 8000 ≈ +800 RPM/s flare
extern uint16_t tc_rpm_dot_thresh;
extern uint16_t tc_max_reduction_pct_x10; // max throttle cut 0-1000 (default 800=80%)
extern uint16_t tc_spark_retard_max_deg;  // max spark retard ° (default 12)
extern uint16_t tc_reduction_rate_x10;    // %×10 per second slew of reduction (default 500=50%/s)

// page0 wire helpers (layout v5 block 191-215). Safe no-ops on short buffers.
constexpr uint16_t kLaunchTcPage0Off = 191u;
constexpr uint16_t kLaunchTcPage0Len = 25u;  // 191..215 inclusive
void launch_tc_serialize_to_page0(uint8_t* page0, uint16_t len) noexcept;
void launch_tc_apply_from_page0(const uint8_t* page0, uint16_t len) noexcept;

// page0 bytes 56–76: trims por cilindro, janela CMP, anti-jerk, rev limiter,
// ckp skip. Partilhado entre boot (main_stm32) e escrita UI — antes o boot
// saltava 56–70 e só aplicava o byte 71, logo trims/cmp_window/antijerk não
// sobreviviam a reboot. Safe no-op se len < 77.
constexpr uint16_t kTrimsDrivePage0Off = 56u;
constexpr uint16_t kTrimsDrivePage0End = 80u;  // exclusive; P3: lê até byte 79 (rev_limit_soft_window @76, 4B)
void apply_page0_trims_driveability(const uint8_t* page0, uint16_t len) noexcept;

// page0[258]: polaridade de captura CKP/CMP (bit0=CKP falling, bit1=CMP falling).
// Default 0 = subida + pull-down (comportamento histórico / Speeduino TrigEdge=0
// para Hall que puxa a GND e gera borda de subida no MCU após inversão da rede).
// Hall open-collector idle-HIGH/pulso-LOW típico: bit1=1 (CMP falling) + pull-up.
// Aplica TIM5 CCxP + GPIOA PUPDR via tim5_ic_set_capture_polarity().
constexpr uint16_t kCapturePolarityPage0Off = 258u;
// DFCO soft ramp-in (u16 ms); imediatamente após polaridade.
constexpr uint16_t kDecelCutRampMsPage0Off = 259u;
extern uint8_t capture_polarity;  // bit0 CKP, bit1 CMP; 1 = falling
void apply_page0_capture_polarity(const uint8_t* page0, uint16_t len) noexcept;

// Timing light (page0 270-275). With the mode on, the spark is fixed at
// timing_light_advance_x10 (no corrections, no knock retard) so the trigger
// offset can be set with a strobe: adjust triggerOffset (whole degrees) and
// trigger_fine_x10 (0.1°) until the light reads the fixed advance.
//   270      timing_light_enable (RAM only: forced off at boot)
//   272-273  timing_light_advance_x10 (s16, 0..300 = 0..30.0°, default 10.0°)
//   274-275  trigger_fine_x10 (s16, -50..50 = ±5.0°, added to the offset)
constexpr uint16_t kTimingPage0Off = 270u;
extern uint8_t timing_light_enable;
extern int16_t timing_light_advance_x10;
extern int16_t trigger_fine_x10;
void apply_page0_timing(const uint8_t* page0, uint16_t len, bool at_boot) noexcept;
void serialize_page0_timing(uint8_t* page0, uint16_t len) noexcept;

constexpr uint8_t kDashpotCurvePts   = 4u;
constexpr uint8_t kIdleSparkCurvePts = 6u;

// Driveability block (page0 276-347, 72 bytes). Offsets inside the block follow the order
// the features were added to the firmware; a byte with no feature behind it stays 0.
//   0-7    decel_entry_delta_rpm_x10[4] (s16): DFCO entry RPM shift at CLT -20/20/60/100 C
//   8-9    idle_i_step_recover / idle_i_step_close (u8 each, 0 = keep): idle integrator steps
//   10-15  idle_fan_air / idle_gear_air / idle_ac_air _x10 (u16, 0-1000): idle air added by load
//   16-31  dashpot_tau_ms[4], dashpot_cap_x10[4] (u16, 0 = keep) by opening 0/10/20/35 %
//   32-34  dashpot_fast_rpm_x10 (u16), dashpot_fast_factor_q8 (u8; 255 = 256 = no shortening)
//   35-46  idle_spark_err_corr_x10[6] (s16, +-30.0 deg) by rpm error; all zero = linear law
//   47-54  ae_de_pw_us[4] (u16 each): tip-out PW by |TPSdot| (same axis as ae_pw_adder_us);
//          all zero = tip-out is half of the tip-in adder
//   58     driveline_enable (0/1); 59-60 driveline_dd_thresh_rpm_x10 (u16, 0 = keep);
//   61     driveline_max_retard_deg (0-30); 62-63 rpm_min (u16, 0 = keep);
//   64-65  rpm_max (u16, 0 = keep); 66-67 clt_min_x10 (s16, 0 = keep);
//   68-69  map_min_bar_x100 (u16, 0 = keep); 70-71 speed min/max km/h (0 = no gate)
//   72-73  stft_gain_ref_delay_ms (u16); 74-75 tc_flare_app_rise_x10; 76-77 tc_flare_hold_ms (0 = keep);
//   78-79  etb_taper_ms (u16, 0 = follow the afterstart duration)
//   55-56  fuel_pw_drop_max_us (u16): largest PW fall per 2 ms step, 0 = off
//   57     overrun_spark_retard_deg (u8, 0-30): retard on a trailing closed throttle, 0 = off
constexpr uint16_t kDriveabilityPage0Off = 276u;
constexpr uint16_t kDriveabilityPage0End = 356u;
extern int16_t  decel_entry_delta_rpm_x10[kDashpotCurvePts];
extern uint8_t  idle_i_step_recover;
extern uint8_t  idle_i_step_close;
extern uint16_t idle_fan_air_x10;
extern uint16_t idle_gear_air_x10;
extern uint16_t idle_ac_air_x10;
extern uint16_t dashpot_tau_ms[kDashpotCurvePts];
extern uint16_t dashpot_cap_x10[kDashpotCurvePts];
extern uint16_t dashpot_fast_rpm_x10;
extern uint16_t dashpot_fast_factor_q8;
extern int16_t  idle_spark_err_corr_x10[kIdleSparkCurvePts];
extern uint16_t ae_de_pw_us[kAeRateTableSize];
extern uint16_t fuel_pw_drop_max_us;
extern uint8_t  overrun_spark_retard_deg;
extern uint8_t  driveline_enable;
extern uint16_t driveline_dd_thresh_rpm_x10;
extern uint8_t  driveline_max_retard_deg;
extern uint16_t driveline_rpm_min_x10;
extern uint16_t driveline_rpm_max_x10;
extern int16_t  driveline_clt_min_x10;
extern uint16_t driveline_map_min_bar_x100;
extern uint8_t  driveline_speed_min_kmh;
extern uint8_t  driveline_speed_max_kmh;
// Ganho do STFT escalonado pelo atraso de transporte (página 0, offset 348).
// kp/ki valem para este atraso; no ponto de operação são multiplicados por
// ref / atraso (clamp 25%..200%). 0 = desligado (ganhos fixos).
extern uint16_t stft_gain_ref_delay_ms;
// TC proxy de rpm_dot (page0 350-353, 0 = mantém o valor): subida de APP que bloqueia o proxy
// (x10 %, 1-1000) e tempo que o corte segura depois do flare (ms, 1-1000).
extern uint16_t tc_flare_app_rise_x10;
extern uint16_t tc_flare_hold_ms;
// Crank→idle ETB taper (page0 354-355): max duration in ms (100-10000); 0 = afterstart duration.
extern uint16_t etb_taper_ms;
void driveability_apply_page0(const uint8_t* page0, uint16_t len) noexcept;
void driveability_serialize_to_page0(uint8_t* page0, uint16_t len) noexcept;

// Rev limiter: retardo progressivo de faísca removido em b565491 (rusEFI-style:
// corte só de combustível, faísca nunca cortada). Offsets 80-85 da page 0
// ficam reservados para não partir o layout do protocolo.

// LTFT aditivo (MS42 TI_AD_ADD_MMV)
extern uint16_t ltft_add_pw_threshold_us;

// Closed-loop / LEARN — page0 offsets 80-85.
// 80: closed_loop_enable (0=open-loop freeze STFT+LTFT, 1=on). Default 1.
// 81: ltft_apply_burn_ve — após APPLY manual ('Y'), 0=VE só RAM; 1=burn page1 se RPM seguro.
// 82-83: closed_loop_post_start_s — segundos após CLT+O2 OK antes de integrar (default 15).
// 84-85: ltft_adapt_min_rpm_x10 — abaixo disto STFT corre, LTFT IIR+LEARN congelam (default 1200 RPM).
extern uint8_t  closed_loop_enable;
extern uint8_t  ltft_apply_burn_ve;
extern uint16_t closed_loop_post_start_s;
extern uint16_t ltft_adapt_min_rpm_x10;

// LTFT authority / rates — page0 offsets 176-183 (após layout version @175).
// mult_clamp: teto |LTFT %×10| (default 250 = ±25%; separado do STFT).
// add_clamp_us: teto |LTFT add| em µs (default 6350).
// learn_div: IIR cell += (stft−cell)/div (default 64; min 1).
// commit_gain_pct: fracção do mean STFT no bake VE (default 50).
// max_step_x10: |ΔLTFT %×10| por tick (0 = sem limite extra além do IIR).
extern uint16_t ltft_mult_clamp_pct_x10;
extern uint16_t ltft_add_clamp_us;
extern uint8_t  ltft_learn_div;
extern uint8_t  ltft_commit_gain_pct;
extern uint16_t ltft_max_step_x10;
// page0[184]: 0 = STFT only (LTFT IIR+LEARN frozen); 1 = adapt LTFT (default).
extern uint8_t  ltft_adapt_enable;

// LEARN thresholds — page0 185-190 (0 no blob → defaults constexpr em fuel_trim.h).
extern uint16_t ltft_learn_ready_hits;           // default 30
extern uint8_t  ltft_learn_max_err_x1000;        // sample |err| max, default 30
extern uint8_t  ltft_learn_ready_max_mean_err;   // default 25
extern uint8_t  ltft_learn_ready_min_stft_x10;   // default 5
extern uint8_t  ltft_learn_ready_max_stft_x10;   // default 150

// Corte de combustível na desaceleração (MS42 TI_PUR)
extern uint16_t decel_cut_tps_threshold_x10;
extern uint32_t decel_cut_entry_rpm_x10;
extern uint32_t decel_cut_exit_rpm_x10;
extern int16_t  decel_cut_min_clt_x10;

// Marcha lenta ETB — posição mínima/máxima da borboleta no idle (unidade: %×10)
// idle_rpm_target: RPM alvo (uint16, RPM direto, ex. 850)
// idle_min_opening_x10: abertura mínima (%×10, ex. 30 = 3.0%)
// idle_max_opening_x10: abertura máxima (%×10, ex. 80 = 8.0%)
extern uint16_t etb_idle_rpm_target;
extern uint16_t etb_idle_min_opening_x10;
extern uint16_t etb_idle_max_opening_x10;

// Idle RPM target vs CLT — 8 pontos, eixo CLT (°C×10); usado pelo ETB idle spark
constexpr uint8_t kIacWarmupPts = 8u;
extern int16_t  iac_clt_axis_x10[kIacWarmupPts];
extern uint16_t iac_idle_target_rpm_x10[kIacWarmupPts];

// ID CAN 11-bit do sensor wideband lambda (WBO2). Default 0x180.
// Gravado em NVM (página 0, offset 138). Aplicado via can_stack_init().
extern uint16_t wbo2_can_id;

// STFT closed-loop tuning (página 0, offsets 140-145)
extern uint16_t stft_kp_x100;        // Kp × 100, default 3 (= 0.03)
// ── EOI 2D (RPM × CLT) — fase de injeção ────────────────────────────────
// Substitui o antigo blend 1D só-RPM (eoi_idle_deg/eoi_blend_rpm_lo/hi).
// Mesmo padrão estrutural de lambda_delay_ms_table (3×3 bilinear, eixos
// calibráveis) — ver interp_eoi_3x3() em fuel_calc.cpp.
//
// Racional físico: closed-valve (EOI baixo, perto da combustão) depende de
// calor da porta/válvula para vaporizar o combustível pousado — a frio não
// há esse calor. Open-valve (EOI alto, perto do cruzamento de válvulas)
// atomiza por arrasto do próprio ar de admissão, menos dependente de
// temperatura — mas ao ralenti o fluxo de ar é fraco mesmo com a válvula
// aberta, então o ganho de open-valve é menor do que a RPM alto.
//
// Defaults das células são PLACEHOLDER, não medição — preservam as duas
// âncoras já validadas (60°@quente/baixoRPM, 355°@qualquer/altoRPM) e
// extrapolam a frio subindo para mais perto de open-valve sem ir ao
// extremo (ver calibration.cpp). Confirmar/ajustar em bancada antes de
// confiar nestes valores.
// NVM: page6 offsets 79-114 (não page0 / não magic v6).
constexpr uint8_t kEoiTableSize = 3u;
extern uint32_t eoi_rpm_axis_x10[kEoiTableSize];  // RPM×10, default 500/2000/5000
extern int16_t  eoi_clt_axis_x10[kEoiTableSize];  // °C×10, default -20/20/90 (assinado — CLT pode ser negativo)
extern uint16_t eoi_table_deg[kEoiTableSize][kEoiTableSize];  // [clt][rpm], ° BTDC combustão

extern uint16_t stft_ki_x1000;       // Ki × 1000, default 10
extern uint16_t stft_clamp_pct_x10;  // clamp ±%, default 150 (= 15.0%)

// X-τ auto-calibration limits (página 0, offsets 146-153)
extern uint16_t xtau_x_min_q8;       // X min Q8, default 64 (= 0.25)
extern uint16_t xtau_x_max_q8;       // X max Q8, default 192 (= 0.75)
extern uint16_t xtau_tau_min;         // τ min cycles, default 10
extern uint16_t xtau_tau_max;         // τ max cycles, default 255

// EWG position PID (página 0, offsets 154-163)
extern uint16_t ewg_kp_x10;          // Kp × 10, default 80
extern uint16_t ewg_ki_x10;          // Ki × 10, default 5
extern uint16_t ewg_kd_x10;          // Kd × 10, default 20
extern uint16_t ewg_pos_min_raw;     // ADC raw at fully closed
extern uint16_t ewg_pos_max_raw;     // ADC raw at fully open

void apply_etb_calibration_from_page(const uint8_t* page, uint16_t len) noexcept;
// SEG-5: invariantes do pedal map prometidos acima — monotónico não-decrescente
// por modo; força [0]=0 e [9]=1000. false = algum modo inválido (caller mantém
// defaults/estado vivo). Aplicado no boot NVM e no apply da UI (página 0x08).
bool pedal_map_sanitize(uint16_t map[4][10]) noexcept;
// Empurra a calibração de sensores (APP/ETB/TPS/plausibilidade) p/ drv::sensors.
void push_sensor_calibration_to_drivers() noexcept;
void sync_etb_calibration_to_page(uint8_t* page, uint16_t len) noexcept;
}  // namespace ems::engine
