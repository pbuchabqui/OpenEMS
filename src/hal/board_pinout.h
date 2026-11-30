#pragma once

/**
 * @file board_pinout.h
 * @brief Pinout at compile time: EMS_BOARD_VGT6 vs EMS_BOARD_RGT6 (default).
 *
 * VGT6 = STM32H562VGT6 LQFP100 (INJ PA5/PB3/PB10/PC4 = TIM2, IGN PE9/11/13/14 = TIM1, ETB GPIOE)
 * RGT6 = STM32H562RGT6 LQFP64  (GPIOA/B/C: WeAct headers)
 *
 *   make firmware BOARD=rgt6   # default
 *   make firmware BOARD=vgt6
 */

#if defined(EMS_BOARD_VGT6)
#  define EMS_BOARD_IS_VGT6 1
#  define EMS_BOARD_NAME "VGT6"
#else
#  define EMS_BOARD_IS_VGT6 0
#  ifndef EMS_BOARD_RGT6
#    define EMS_BOARD_RGT6 1
#  endif
#  define EMS_BOARD_NAME "RGT6"
#endif

// BRANCH oc-modo-sw-bsrr: tudo por GPIO BSRR na ISR do TIM5 (modo software, linha de base do A/B). O main tem 1/1.
// INJ/IGN no comparador de saída do timer (padrão OEM; hal/out_oc.h, docs/output_compare_plan.md):
// IGN em TIM1 (VGT6) / TIM8 (RGT6), INJ em TIM2. Padrão 1 por decisão do usuário (2026-11-30),
// sem medição de bancada ainda. 0 = BSRR na ISR do TIM5, nos mesmos pinos (baseline do A/B).
// Vive aqui (e não em out_oc.h) para o ewg_driver.cpp, que não inclui out_oc.h, ver o mesmo valor.
#ifndef EMS_OUT_HW_OC_IGN
#  define EMS_OUT_HW_OC_IGN 0
#endif
#ifndef EMS_OUT_HW_OC_INJ
#  define EMS_OUT_HW_OC_INJ 0
#endif

// Analog knock front-end is DNP on v1. Default 0: a floating PA5 would
// open a window on noise, and knock_cycle_complete() ratchets the
// threshold down — false retard on a running engine. Set to 1 only with
// the analog front-end populated.
#ifndef EMS_KNOCK_HW_PRESENT
#  define EMS_KNOCK_HW_PRESENT 0
#endif

// 0 on Hall 60-2. Encoder tree defines 1. Used only for STFT Ki default
// (5 production / 10 encoder) — capture paths stay separate.
#ifndef EMS_MT6835_ENCODER
#  define EMS_MT6835_ENCODER 0
#endif
