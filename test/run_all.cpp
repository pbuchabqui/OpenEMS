/**
 * @file test/run_all.cpp
 * Host-test entry: fixed suite order (hygiene PR-06). PASS count must stay exact.
 */
#include <cstdio>
#include "test/harness.h"
#include "test/suite_registry.h"

int main(void) {
    printf("OpenEMS Host Regression Tests\n");
    printf("============================================================\n");

    // ── ETB Driver ────────────────────────────────────────────────────────────
    printf("\n=== ETB DRIVER ===");
    test_etb_driver_adc_to_percent();
    test_etb_driver_init_and_state();
    test_etb_driver_init_fault_tps1_open();
    test_etb_driver_init_fault_tps2_short();
    test_etb_driver_read_sensors_valid();
    test_etb_driver_read_sensors_mismatch();
    test_etb_driver_read_sensors_null();
    test_etb_driver_set_motor_pwm();
    test_etb_driver_shutdown();
    test_etb_apply_output();
    test_etb_rev_cut_request();
    test_etb_follow_fault();
    test_etb_follow_rearm_once();
    test_etb_driver_clear_fault();

    // ── ETB Control ───────────────────────────────────────────────────────────
    printf("\n=== ETB CONTROL ===");
    test_etb_set_get_drive_mode();
    test_etb_is_ready();
    test_etb_enter_limp_mode();
    test_etb_set_idle_control_and_spark_trim();
    test_etb_get_throttle_position();
    test_etb_control_loop_rpm_cutoff();
    test_etb_control_loop_sensor_fault_triggers_limp();

    // ── ETB Autocal (power-on) ────────────────────────────────────────────────
    printf("\n=== ETB AUTOCAL ===");
    test_etb_autocal_success();
    test_etb_autocal_abort_engine_turning();
    test_etb_autocal_span_too_small();
    test_etb_autocal_persist_and_fallback();
    test_etb_autocal_skip_no_harness();

    // ── Torque Manager ────────────────────────────────────────────────────────
    printf("\n=== TORQUE MANAGER ===");
    test_torque_manager_init();
    test_torque_manager_enter_limp();

    // ── CKP Decoder ───────────────────────────────────────────────────────────
    printf("\n=== CKP DECODER / SYNC ===");
    test_ckp_rpm_math();
    test_ckp_initial_state();
    test_ckp_half_sync();
    test_ckp_full_sync();
    test_ckp_tooth_index_increments();
    test_ckp_instant_rpm_360();
    test_ckp_skip_after_silence();
    test_ckp_loss_of_sync_too_many_teeth();
    test_ckp_loss_of_sync_early_gap();
    test_ckp_noise_rejection();
    test_ckp_stall_poll();
    test_ckp_phantom_rpm_unsync();
    test_ckp_rpm_jump_recovery();
    test_ckp_stall_poll_no_false_positive();
    test_ckp_crank_activity_gate();
    

    // ── Sensors ───────────────────────────────────────────────────────────────
    printf("\n=== SENSORS ===");
    test_sensors_validate_range();
    test_sensors_validate_values();
    test_sensors_health_status();
    test_sensors_calibration();
    test_sensors_tick_100ms_clt_iat();
    test_sensors_fault_cure_debounce();
    test_sensors_tick_pedal_publishes();
test_sensors_bench_app_fixed();
    test_sensors_pedal_range_ceiling();
    test_sensors_pedal_plausibility_time();
    test_sensors_map_baro_refuses_vacuum();
    test_sensors_maf_freq_capture();

    // ── Fuel Calc ─────────────────────────────────────────────────────────────
    printf("\n=== FUEL CALC ===");
    test_fuel_calc_req_fuel_us();
    test_fuel_calc_final_pw();
    test_fuel_corr_functions();
    test_fuel_decel_cut();
    test_fuel_decel_cut_gates();
    test_fuel_inj_duty_protection();
    test_fuel_baro();

    // ── Ignition Calc ─────────────────────────────────────────────────────────
    printf("\n=== IGN CALC ===");
    test_ign_iat_correction();
    test_ign_clt_correction();
    test_ign_antijerk();
    test_ign_clamp_and_total_advance();
    test_ign_dwell();

    // ── Auxiliaries ───────────────────────────────────────────────────────────
    printf("\n=== AUXILIARIES ===");
    test_aux_init_and_idle();
    test_aux_pump_prime();
    test_aux_ticks_no_crash();

    // ── Knock ─────────────────────────────────────────────────────────────────
    printf("\n=== KNOCK ===");
    test_knock_init_and_threshold();
    test_knock_window();
    test_knock_detection_and_recovery();
    test_knock_dead_sensor();

    // ── Fuel Calc — Segunda Fase ──────────────────────────────────────────────
    printf("\n=== FUEL CALC (fase 2) ===");
    test_fuel_table_lookups();
    test_fuel_default_req_and_base_default();
    test_fuel_default_fast();
    test_fuel_corr_iat_density();
    test_fuel_ae();
    test_fuel_adaptives_reset();
    test_fuel_ltft_o2_plausibility();
    test_fuel_lambda_delay();
    test_fuel_eoi_2d();
    test_fuel_interp_3x3_characterization();
    test_fuel_stft();
    test_fuel_stft_delayed();
    test_fuel_trim_holdoff();
    test_fuel_stft_gain_schedule();
    test_fuel_stft_ltft_cascade();
    test_fuel_cascade_plants();
    test_fuel_ltft_cell_crossing();
    test_injector_scurve();
    test_fuel_delta_p_compensation();
    test_fuel_ltft();
    test_ltft_adapt_enable();
    test_fuel_trim_dtcs();
    test_fuel_ltft_authority();
    test_fuel_closed_loop_gates();
    test_fuel_ltft_apply_nearest();
    test_fuel_ltft_accum();
    test_fuel_ltft_accum_commit_ve();
    test_fuel_ltft_center_gate();
    test_fuel_inj_two_slope();
    test_spark_skip();
    test_ewg_control();
    test_ewg_position();
    test_flex_fuel_conversions();
    test_ac_request_debounce();
    test_nvm_boot_page_helpers();
    test_nvm_boot_table_loaders();
    test_nvm_boot_rejects_zeroed_corrections();
    test_nvm_boot_rejects_zeroed_pedal_and_boost();
    test_nvm_boot_rejects_zeroed_ve_spark_lambda();
    test_nvm_boot_ntc_curves();
    test_nvm_boot_pedal_map_invariants();
    test_nvm_boot_boost_target_clamp();
    test_sched_angle_tables();
    test_sched_inj_pw_pair();
    test_sched_angle_equivalence();
    test_uart_host_contract();
    test_sd_state_machine();
    test_usb_cdc_host_ring();
    test_vehicle_inputs_bridge();

    // ── Ign Calc — Segunda Fase ───────────────────────────────────────────────
    printf("\n=== IGN CALC (fase 2) ===");
    test_ign_get_advance();
    test_ign_dwell_vbatt_rpm();
    test_ign_idle_spark_correction();

    // ── ETB Control C++ ns ───────────────────────────────────────────────────
    printf("\n=== ETB CONTROL (C++ ns) ===");
    test_etb_cpp_update();

    // ── Torque Manager C++ ns ──────────────────────────────────────────────
    printf("\n=== TORQUE MANAGER (C++ ns) ===");
    test_torque_manager_cpp_update();
    test_torque_tc_flare_proxy();
    test_torque_crank_taper();
    test_launch_tc_page0_roundtrip();

    // ── CKP — Segunda Fase ───────────────────────────────────────────────────
    printf("\n=== CKP (fase 2) ===");
    
    
    test_ckp_cmp_glitch_count();

    // ── Sensors — Segunda Fase ───────────────────────────────────────────────
    printf("\n=== SENSORS (fase 2) ===");
    test_sensors_on_tooth();
    test_diag_clear_if_not_critical();
    test_sensors_diag_plausibility_rule();
    test_sensors_diag_range_out_of_isr();
    test_sensors_diag_plausibility_poll();
    test_sensors_diag_adc_recovery();
    test_sensors_diag_dma_fault();
    test_sensors_reset_zeroes_volatile_buffers();
    test_etb_d_term_saturates();
    test_etb_d_scale_no_saturation();
    test_etb_follow_saturation_blindspot();
    test_map_window_angular();
    test_sensors_tick_50ms();
    test_sensors_fuel_press_absent();
    test_sensors_set_range();
    test_sensors_etb_harness_present();
    test_sensors_vbatt_dedicated_channel();
    test_sensors_table_entry_setters();
    test_sensors_pressure_cal();

    // ── Knock — Segunda Fase ──────────────────────────────────────────────────
    printf("\n=== KNOCK (fase 2) ===");
    test_knock_window_cycle_end();
    test_knock_save_to_nvm();

    // ── Auxiliaries — Segunda Fase ────────────────────────────────────────────
    printf("\n=== AUXILIARIES (fase 2) ===");
    test_aux_test_getters();

    // ── Timer HAL ────────────────────────────────────────────────────────────
    printf("\n=== TIMER HAL ===");
    test_timer_stubs();
    test_timer_pwm_psc_arr();
    test_out_pins_bsrr_rgt6();

    // ── TABLE3D ──────────────────────────────────────────────────────────
    printf("\n=== TABLE3D ===");
    test_table3d_all();

    // ── ECU SCHED ───────────────────────────────────────────────────────
    printf("\n=== ECU SCHED ===");
    test_ecu_sched_setters();
    test_ecu_sched_angle_table();
    test_ecu_sched_wasted_to_sequential();
    test_knock_window_scheduler_wiring();
    test_ecu_sched_cmp_revalidation_after_sync_loss();
    test_ecu_sched_noise_rejects_sequential();
    test_ecu_sched_recovers_after_fallback();
    test_ecu_sched_inhibit_masks();
    test_ecu_sched_mspark();
    test_ecu_sched_eoi_lead_deg_sanitize();
    test_ecu_sched_presync();
    test_ecu_sched_dwell_watchdog();

    // ── QUICK CRANK ─────────────────────────────────────────────────────
    printf("\n=== QUICK CRANK ===");
    test_quick_crank_all();

    // ── TRANSIENT FUEL ──────────────────────────────────────────────────
    printf("\n=== TRANSIENT FUEL ===");
    test_transient_fuel_all();

    // ── MAP ESTIMATOR ───────────────────────────────────────────────────
    printf("\n=== MAP ESTIMATOR ===");
    test_map_estimator_all();

    // ── MISFIRE DETECT ──────────────────────────────────────────────────
    printf("\n=== MISFIRE DETECT ===");
    test_misfire_all();

    // ── DIAGNOSTIC MANAGER ──────────────────────────────────────────────
    printf("\n=== DIAGNOSTIC MANAGER ===");
    test_usb_tx_budget_without_config();
    test_flex_freq_window();
    test_adc_init_skips_when_ok();
    test_diagnostic_tick_stamps_events();
    test_diagnostic_manager_all();

    // ── HAL ADC ───────────────────────────────────────────────────────────
    printf("\n=== HAL ADC ===");
    test_hal_adc_all();

    // ── HAL FLASH (NVM) ─────────────────────────────────────────────────
    printf("\n=== HAL FLASH (NVM) ===");
    test_hal_flash_all();

    // ── XTAU AUTOCALIB ──────────────────────────────────────────────────
    printf("\n=== XTAU AUTOCALIB ===");
    test_xtau_autocalib_all();

    // ── PAGE0 TRIMS / DRIVEABILITY (boot restore) ───────────────────────
    printf("\n=== PAGE0 TRIMS/DRIVEABILITY ===");
    test_page0_trims_driveability();
    test_page0_capture_polarity();

    // ── ECU SCHED FASE 2 ────────────────────────────────────────────────
    printf("\n=== ECU SCHED (fase 2) ===");
    test_ecu_sched_hardware_init();
    test_ecu_sched_ccr_write();
    test_ecu_sched_late_events();
    test_ecu_sched_golden_min_lead_timestamp();
    test_ecu_sched_golden_far_target_timestamp();
    test_ecu_sched_golden_dispatch_past_counts_late();
    test_ecu_sched_golden_queue_sorted();
    test_ecu_sched_golden_seq_angle_table_size();
    test_ecu_sched_mspark_angle_table_margin();
    test_ecu_sched_golden_dispatch_identity();
    test_ecu_sched_dwell_watchdog_fires();
    test_ecu_sched_watchdog_poll_independent_of_main_loop();
    test_ecu_sched_inj_watchdog_fires();
    test_ecu_sched_presync_table();

    // ── VERIFICAÇÃO MATEMÁTICA ─────────────────────────────────────────────
    printf("\n=== VERIFICAÇÃO MATEMÁTICA ===");
    test_math_req_fuel();
    test_math_table3d_bilinear();
    test_math_corrections();
    test_math_stft_gains();
    test_math_inj_scheduler_ticks();
    test_math_xtau_convergence();
    test_dfco_ramp_fraction();
    test_fuel_pw_limit_drop();
    test_overrun_spark_retard();
    test_driveability_page0();
    test_ae_de_table();
    test_driveline_retard();
    test_driveline_page0();
    test_engine_calc_driveline_retard();
    test_engine_calc_spark_skip_follows_cam_phase();
    test_idle_air_and_dashpot();
    test_driveability_wire_rules();
    test_dfco_entry_shaped_by_clt();
    test_idle_spark_error_curve();
    test_engine_calc_overrun_retard();
    test_engine_calc_antijerk_tip_in();
    test_engine_calc_tpsdot_source_on_etb_fault();
    test_engine_calc_pw_drop_limit();
    test_engine_calc_dwell_floor();
test_engine_calc_bench_lambda_closes_loop();
test_engine_calc_mspark_dwell_follows_normal();
    test_engine_calc_limp_rpm_hysteresis();
    test_output_test_enter_shuts_etb();
    test_aux_fan_clt_fault();
    test_aux_pins_safe_early();
    test_aux_fan_clt_fault_via_ticks();
    test_aux_pump_boot_prime_then_rpm();
    test_engine_calc_map_fault_runs_on_model();
    test_engine_calc_vbatt_fault_safe_values();
    test_math_xtau_steady_and_step();
    test_math_production_tables();
    test_math_misfire_threshold();
    test_math_misfire_fuel_cut_inhibit();
    test_math_misfire_window_wrap();
    test_math_crc32_table();

    // ── CKP FASE 2 (snap fields, prime, phase_A, tooth_index) ─────────────
    printf("\n=== CKP (fase 3) ===");
    test_ckp_prime_on_tooth();
    test_ckp_prime_no_rearm_on_cranking_edge();
    test_ckp_snap_fields();
    test_ckp_tooth_index_progression();
    test_ckp_lost_tooth_loses_sync();
    test_ckp_noise_never_adds_or_loses_teeth();
    test_ckp_noise_after_tooth_keeps_real_edge();
    test_ckp_noise_above_substitute_threshold();
    test_ckp_phase_toggle();

    // ── UI PROTOCOL / TUNERSTUDIO ENVELOPE ────────────────────────────────
    printf("\n=== UI PROTOCOL / TS ENVELOPE ===");
    test_crc32_vectors();
    test_legacy_protocol_regression();
    test_ts_envelope_basic();
    test_ts_envelope_crc_reject();
    test_ts_envelope_read_write_burn();
    test_ts_envelope_burn_gate();
    test_ui_chip_idcode();
    test_nvm_scratch_slot();
    test_ui_boot_op_diag();
    test_ui_isr_diag();
    test_ui_cs_prof();
    test_ui_oc_diag();
    test_ui_adc_raw();
    test_ui_adc_regs();
    test_ts_axes_page();
    test_ts_envelope_canid_forms();
    test_och_launch_tc_status();
    test_och_vbatt_fault_status();
    test_ui_parser_stray_control_bytes();
    test_och_clt_above_87c();
    test_ui_parser_interbyte_timeout();
    test_ecu_sched_inhibit_midcharge();
    test_ecu_sched_on_stall();
    test_limp_gating_cut_families();
    test_limp_gating_hysteresis_and_protect();
    test_ecu_sched_queue_across_tim5_wrap();
    test_can_stack_tx_single_buffer();
    test_can_stack_refused_tx_is_retried();
    test_can_stack_fco_uses_real_dt();
    test_can_stack_fco_uses_configured_flow();
    test_can_stack_wbo2_fault_reaches_0x401();
    test_can_stack_wbo2_plausibility();
    test_can_rx_ignores_extended_and_remote();
test_can_stack_wbo2_api();
test_can_stack_bus_off_recovery();
    test_can_stack_rx_overrun_dtc();
    test_och_live_ve_byte();
    test_ts_envelope_signature_via_r();
    test_ts_whole_page_800();
    test_page0_tail_fields_do_not_collide();
    test_page0_rewrite_is_identity();
    test_install_engine_config_per_field();
    test_install_timing_light_mode();
    test_install_output_test_over_envelope();
    test_page0_survives_reboot();
    test_table_burn_persists_layout();
    test_adaptives_reset_cmd_z();
    test_ltft_apply_cmd_y();
    test_destructive_cmd_interlock();
    test_ltft_hit_matches_ve_dominant_cell();
    test_ltft_accum_page12();
    test_ltft_page_offsets_20();
    test_ltft_pages_reject_writes();

    printf("\n=== OUTPUT TEST (teste de saídas) ===");
    test_output_test_enter_gate();
    test_output_test_fire_inj();
    test_output_test_busy_window();
    test_output_test_fire_ign_watchdog();
    test_output_test_rpm_abort();
    test_output_test_crank_activity();
    test_output_test_keepalive_timeout();
    test_output_test_suspends_aux();
    test_output_test_bypasses_inhibit_mask();
    test_output_test_bench_pw_lock();

    printf("\n=== FUEL PHYSICS (oráculo físico independente) ===");
    test_fuel_physics_req_fuel();
    test_fuel_physics_pw_points();
    test_fuel_physics_altitude_and_limits();
    test_fuel_physics_xtau_steady_state();
    test_fuel_physics_delta_p();
    test_fuel_physics_ltft_learns_whole_error();
    test_knock_threshold_never_drifts_above_calibration();
    test_fuel_physics_map_estimator_unbiased();
    test_table_interpolation_unbiased();
    test_fuel_physics_crank_fuel_continuous();
    test_engine_calc_pw_matches_physics();
    test_engine_calc_advance_and_timing_light();
    test_engine_calc_cranking();
    test_engine_calc_cuts();

    printf("\n=== DATALOG (cartão SD, blocos brutos) ===");
    test_datalog_block_format();
    test_datalog_sequence_and_latency();
    test_datalog_ring_overflow();
    test_datalog_resume_after_reboot();
    test_datalog_region_full();
    test_datalog_enable_and_rate();
    test_datalog_protocol_cmd_l();
    test_datalog_failures();

    printf("\n=== OUTPUT COMPARE (INJ/IGN por hardware) ===");
    test_out_oc_table_and_enable_mask();
    test_out_oc_model_fires_in_time_order();
    test_out_oc_sched_edge_on_tick();
    test_out_oc_sched_fallbacks();
    test_out_oc_sched_switch_off_is_bsrr();
    test_out_oc_sched_purge_armed_assert();
    test_out_oc_sched_cancel_after_match();
    test_out_oc_sched_keep_charging_coil();
    test_out_oc_sched_drop_unarmed();
    test_out_oc_sched_orphan_backstop();
    test_out_oc_sched_prime_and_test_pulse();

    // ── Summary ───────────────────────────────────────────────────────────────
    printf("\n============================================================\n");
    printf("Results: %d PASS  %d FAIL\n", g_pass, g_fail);

    return (g_fail == 0) ? 0 : 1;
}
