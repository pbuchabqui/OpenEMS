# OpenEMS — Pinout (RGT6 / VGT6)

> **Status:** vigente · validado 2026-11-30 (doc-check + conferência pontual contra o código)

**Fonte de verdade do pinout.** Detalhe completo por pino dos dois packages
suportados. O `README.md` mantém apenas o resumo das diferenças e aponta para
aqui. Código de referência: `ecu_sched.cpp` (INJ/IGN PREARM/COMMIT), `hal/out_oc.h` (comparador dos timers), `hal/out_pins.h`
(mapas + `static_assert` por board), `etb_driver.cpp`, `timer.cpp`
(CKP/CMP/ETB PWM), `adc.cpp`.

O firmware selecciona o package no **build** (não em runtime):

```bash
make firmware BOARD=rgt6   # default — WeAct LQFP64
make firmware BOARD=vgt6   # LQFP100 (INJ PA5/PB3/PB10/PC4 no TIM2, IGN/ETB em PE*)
# bins: /tmp/openems-build/bin/openems-rgt6.bin | openems-vgt6.bin
```

## Prioridade de timer e pino

> **Branch `oc-modo-sw-bsrr`:** tudo por GPIO BSRR na ISR do TIM5 (modo software, linha de base do A/B) por padrão (`EMS_OUT_HW_OC_IGN=0`, `EMS_OUT_HW_OC_INJ=0`); o `main` tem 1/1. Os pinos são os mesmos nos dois.

INJ e IGN têm prioridade de timer e de pino sobre todos os demais periféricos (decisão do usuário,
2026-11-30): quando houver conflito, o outro periférico muda (ADC, EWG, VVT, SWO, leitura do ARM).
Ficam fixos o CKP/CMP no TIM5 (`PA0`/`PA1`, base de tempo do motor), USB, SWD e CAN. As saídas podem
ir ao comparador do timer como nas ECUs OEM (`src/hal/out_oc.h`, `docs/output_compare_plan.md`).

## RGT6 vs VGT6 — diferença de pinout

| | **RGT6** (`BOARD=rgt6`, default) | **VGT6** (`BOARD=vgt6`) |
|--|----------------------------------|---------------------------|
| Package | LQFP64 | LQFP100 |
| Portas GPIO | A, B, C | A–E |
| WeAct típica | H562RGT6 | H562VGT6 |
| Flag C | `-DEMS_BOARD_RGT6` | `-DEMS_BOARD_VGT6` |
| Bin | `openems-rgt6.bin` | `openems-vgt6.bin` |

**Porquê divergir:** o RGT6 **não tem port E**. No VGT6 a IGN e o ETB ficam em **PE\*** e os
injetores nos quatro canais do TIM2 (PA5/PB3/PB10/PC4), pela prioridade de timer e pino de INJ/IGN.
No RGT6 os pinos PE não existem — INJ/IGN/ETB foram redistribuídos por A/B/C.

### Comparação lado a lado (o que muda)

| Função | **RGT6** (`BOARD=rgt6`) | **VGT6** (`BOARD=vgt6`) | Notas |
|--------|--------------------------|--------------------------|--------|
| CKP | **PA0** TIM5_CH1 AF2 | PA0 TIM5_CH1 AF2 | Igual |
| CMP | **PA1** TIM5_CH2 AF2 | PA1 TIM5_CH2 AF2 | Igual |
| UART1 TX/RX | **PA9 / PA10** | PA9 / PA10 | Igual |
| USB DM/DP | **PA11 / PA12** | PA11 / PA12 | Igual |
| CAN | **PB8 / PB9** | PB8 / PB9 | Igual |
| LED | **PB2** | PB2 | Igual |
| **INJ1** | **PA15** | **PA5** | VGT6 TIM2_CH1 AF1 (sem pull-up no reset; o PA15 tem o do JTDI) |
| **INJ2** | **PB3** | **PB3** | TIM2_CH2 AF1; perde o SWO (não habilitar trace) |
| **INJ3** | **PC10** | **PB10** | VGT6 TIM2_CH3 AF1 (no header da WeAct VGT6); WeAct RGT6: PB10/11 **não** no header |
| **INJ4** | **PC11** | **PC4** | VGT6 TIM2_CH4 AF1 |
| **IGN1** | **PC6** | **PE9** | Remap RGT6 |
| **IGN2** | **PC7** | **PE11** | Remap RGT6 |
| **IGN3** | **PC8** | **PE13** | Remap; ⚠️ vs SDMMC PC8 |
| **IGN4** | **PC9** | **PE14** | Remap RGT6; VGT6 no TIM1_CH4 (o PE15 em AF1 é TIM1_BKIN) |
| **ETB PWM** | **PA6** TIM3_CH1 AF2 | **PE5** TIM15_CH1 AF4 | Timer e pino diferentes |
| **ETB DIR open** | **PA8** | **PE7** | Remap RGT6 |
| **ETB DIR close** | **PB4** | **PE8** | Remap RGT6 |
| ETB_TPS1 / TPS2 | PA2 / PC5 | PA2 / PC5 | Igual (ADC) |
| EWG PWM | PB10 TIM2_CH3 | — | VGT6: TIM2 e PB10 são dos injetores; EWG diferido, precisa de outro timer (`ewg_driver.cpp` barra `EMS_EWG_POPULATED`) |
| EWG DIR | PA7 (+ PD3 no driver, **sem GPIOD no RGT6**) | — | VGT6: PA7 é o KNOCK |
| Flex / VVT | PB5 / PB6–7 | PB5 / PB6–7 | Igual |
| Pedido A/C | PB11 (entrada, pull-down, ativo alto, debounce 50 ms) | PB11 | `hal/ac_request.cpp`; WeAct RGT6 não expõe PB11 no header |
| ADC sensores (MAP…OIL) | ver tabela ADC | ver tabela ADC | VGT6: KNOCK em PA7, FUEL_PRESS em PA6 |

### Drive eléctrico

| | RGT6 | VGT6 |
|--|------|------|
| INJ/IGN | comparador: IGN TIM8, INJ1/2 TIM2; INJ3/4 **BSRR** (sem timer) | comparador: INJ TIM2, IGN TIM1; BSRR multi-porto (A/B/C/E) com `EMS_OUT_HW_OC_*=0` |
| ETB PWM | TIM3 @ PA6 | TIM15 @ PE5 |
| TIM OC | IGN TIM8_CH1–4 (PC6–9 AF3), INJ1/2 TIM2_CH1/2 (PA15/PB3 AF1); INJ3/4 sem timer | IGN TIM1_CH1–4 (PE9/11/13/14 AF1), INJ TIM2_CH1–4 (PA5/PB3/PB10/PC4 AF1) |

### Conflitos / limitações WeAct RGT6

| Pino | Nota |
|------|------|
| **PB10 / PB11** | No coreboard WeAct **não saem nos headers** — **não usar para INJ** (por isso INJ3/4 = PC10/11) |
| **PC8 / PC9** | IGN3/4; colidem com SDMMC D0/D1. O datalog em SD só existe na VGT6 (`docs/datalog.md`) |
| **PC10 / PC11** | INJ3/4; colidem com SDMMC D2/D3. PC12 (CK) e PD2 (CMD) completam o SDMMC1 |
| **PD3** | EWG DIR IN2 no driver — **inexistente no RGT6** |

### Fiação ao mudar de placa

- **VGT6 → RGT6:** religar todos os PE\* de INJ/IGN/ETB para a coluna RGT6;
  CKP/CMP/UART/USB/CAN/ADC iguais.
- **RGT6 ↔ VGT6:** gravar o binário correcto (`BOARD=…`). Flash cruzado = pinos
  errados.

## Crank / cam / comms (comum)

| Funcao | Peripheral | Pino |
|---|---|---|
| CKP | TIM5_CH1 AF2 | **PA0** (pull-down) |
| CMP | TIM5_CH2 AF2 | **PA1** (pull-down) |
| UART TX | USART1 AF7 | **PA9** |
| UART RX | USART1 AF7 | **PA10** (pull-up) |
| USB DM/DP | USB AF10 | **PA11 / PA12** |
| CAN RX/TX | FDCAN1 AF9 | **PB8 / PB9** |
| LED heartbeat | GPIO | **PB2** |

## Injecção / ignição — por board

**RGT6** (`BOARD=rgt6`):

| Funcao | Pino | Notas |
|---|---|---|
| INJ1 | **PA15** | header WeAct |
| INJ2 | **PB3** | header WeAct |
| INJ3 | **PC10** | header WeAct (não PB10) |
| INJ4 | **PC11** | header WeAct (não PB11) |
| IGN1 | **PC6** | push-pull |
| IGN2 | **PC7** | |
| IGN3 | **PC8** | ⚠️ vs SDMMC D0 |
| IGN4 | **PC9** | ⚠️ vs SDMMC D1 |

**VGT6** (`BOARD=vgt6`):

| Funcao | Pino | Notas |
|---|---|---|
| INJ1–4 | **PA5 / PB3 / PB10 / PC4** | TIM2_CH1–4 AF1 (padrão); BSRR com `EMS_OUT_HW_OC_INJ=0` |
| IGN1–4 | **PE9 / PE11 / PE13 / PE14** | TIM1_CH1–4 AF1 (padrão); BSRR GPIOE com `EMS_OUT_HW_OC_IGN=0` |

Ordem de canais BSRR = `ECU_CH_*`:
`[INJ3, INJ4, INJ1, INJ2, IGN4, IGN3, IGN2, IGN1]`. Actuadores active-high;
safe = LOW. Boot safe: `ecu_sched_outputs_safe_early()` → `out_pins_hw_init()`
(RGT6: PA15 JTDI pull-up; VGT6: PE\* LOW no arranque).

## ETB / EWG / AUX — por board

**RGT6:**

| Funcao | Peripheral | Pino |
|---|---|---|
| ETB PWM | TIM3_CH1 AF2 | **PA6** |
| ETB DIR open (IN1) | GPIO | **PA8** |
| ETB DIR close (IN2) | GPIO | **PB4** |
| ETB_TPS1 / TPS2 | ADC1 | **PA2 / PC5** |
| EWG PWM | TIM2_CH3 | **PB10** (WeAct: pode não sair no header) |
| EWG DIR | GPIO | PA7 / PD3 (PD3 só c/ GPIOD) |
| Flex / VVT | EXTI / TIM4 | **PB5** / **PB6–PB7** |

**VGT6:**

| Funcao | Peripheral | Pino |
|---|---|---|
| ETB PWM | TIM15_CH1 AF4 | **PE5** |
| ETB DIR open / close | GPIO | **PE7 / PE8** |
| ETB_TPS / Flex / VVT | | iguais à coluna RGT6 (ADC/PB5–7) |

> Os limites TPS1/TPS2 do ETB são recalibrados a cada power-on por varredura dos
> batentes (`etb_autocal`); a última calibração boa é persistida (EtbCalRecord,
> setor adaptativo) como fallback. Ver `docs/estado_e_hardening.md` (ETB).

## Relés — bomba e ventoinha (**difere por package**)

| Funcao | **RGT6** | **VGT6** | Constante |
|---|---|---|---|
| Ventoinha | **PB12** (BSRR GPIOB) | **PE12** (BSRR GPIOE) | `kFanPin` |
| Bomba de combustível | **PB13** (BSRR GPIOB) | **PE10** (BSRR GPIOE) | `kPumpPin` |

Definidos em `src/engine/auxiliaries.cpp` sob `#if EMS_BOARD_IS_VGT6`.
Lógica: `run_pump_control()` faz prime de 2 s no key-on, mantém ligada com
RPM > 0 e **corta 2 s após RPM = 0** (`kPumpOffDelayMs = 2000`); `run_fan_control()`
usa histerese CLT 95 °C liga / 90 °C desliga. Ambos suspensos durante
`output_test_active()`.

**TLE8888:** não é usado nesta ECU (driver removido do firmware). As saídas
INJ/IGN saem direto por GPIO; `PE14` e `PE3` (antigos INJEN/IGNEN) e o SPI2
(`PB12`–`PB15`) ficam livres.

No VGT6 os relés ficam em `GPIOE` (`PE10`/`PE12`). ⚠️ **`PE1` não existe no STM32H562VGTx LQFP100**
(pad 98 = VCAP) — ver `stm32h562_ref.md` §3.1. Restantes PE: IGN PE9/11/13/14,
ETB PE5/7/8; `PE15` lê o ARM da carrier; PE0/2/4/6 ficaram livres (as INJ foram para o TIM2). Partilhar o porto com INJ/IGN é seguro: o
acionamento é por **BSRR**, set/reset atómico por bit, sem read-modify-write.

> ⚠️ **O RGT6 mantém o conflito** — `PB12`/`PB13` continuam a colidir com o SPI2
> lá. O RGT6 não é o alvo da placa de interface; se vier a ser, tem de resolver
> isto (não tem GPIOE). O mesmo SPI2 é candidato a um futuro **TPIC8101** (knock).

## ADC (sensores) — por package (`src/hal/adc.cpp`, `kKnockInp`/`kFuelInp`)

| Funcao | ADC | Pino / INP |
|---|---|---|
| MAP | ADC1 | **PA3** / INP15 |
| TPS | ADC1 | **PA4** / INP18 |
| KNOCK | ADC1 | RGT6 **PA5** / INP19 · VGT6 **PA7** / INP7 |
| ETB_TPS1 | ADC1 | **PA2** / INP14 |
| ETB_TPS2 | ADC1 | **PC5** / INP8 |
| APP1 | ADC1 | **PC0** / INP10 |
| APP2 | ADC1 | **PC2** / INP12 |
| CLT | ADC2 | **PB0** / INP9 |
| IAT | ADC2 | **PB1** / INP5 |
| FUEL_PRESS | ADC2 | RGT6 **PC4** / INP4 · VGT6 **PA6** / INP3 |
| OIL_PRESS | ADC2 | **PC1** / INP11 |
| VBATT | ADC2 | **PC3** / INP13 |

**Nota:** WBO2 lambda exclusivamente via CAN (FDCAN1). Sem ADC O2.

No VGT6 o `PA5` (INJ1) e o `PC4` (INJ4) nunca são postos em analógico pelo `adc_init` (que também roda
em runtime). ADC1 e ADC2 ficam single-ended explícito (`DIFSEL` = 0): o `PA5` é INN18 e o `PA7` é INN3.

**Donos dos pinos no VGT6** (quem configura e quando):

| Pino | Dono | Configura | Quando |
|---|---|---|---|
| PA5, PB3, PB10, PC4 | INJ1–4 | `out_pins_hw_init` (GPIO LOW), depois `out_oc_hw_init` (AF1 do TIM2; `EMS_OUT_HW_OC_INJ=0` deixa em GPIO) | boot (Reset_Handler / openems_init); OC depois do `ECU_Hardware_Init` |
| PE9, PE11, PE13, PE14 | IGN1–4 | idem, AF1 do TIM1 (`EMS_OUT_HW_OC_IGN=0` deixa em GPIO) | idem |
| PE15 | leitura do ARM (carrier) | entrada | firmware não lê hoje |
| PA6, PA7 | FUEL_PRESS, KNOCK | `adc_init` (analógico) | boot e re-init |
| PB10 (EWG) | — | `tim2_pwm_init` não pode rodar: `ewg_driver.cpp` barra `EMS_EWG_POPULATED` no VGT6 | — |

**Nota (VBATT em PC3):** o canal era `EWG_POS`. Com o EWG diferido na placa de
interface v1, `PC3` passou a VBATT com divisor externo 0–18 V → 0–3,3 V. Antes, VBATT
partilhava o pino do `ETB_TPS2` e era **fixada em 12000 mV** com o chicote do ETB
ligado — o que subestimava o dead-time do injetor e encurtava o dwell num cranking
real (a bateria cai a 9–10 V). A realimentação de posição do EWG ficou sem canal:
`ewg_driver_read_position_raw()` devolve 0 até o EWG voltar na v2.

**Histórico de pinout (2026-07):**

- OIL: PC5 → **PC1** (PC5 fica ETB_TPS2).
- Dual-board: `-DEMS_BOARD_RGT6` / `-DEMS_BOARD_VGT6` (`src/hal/board_pinout.h`).
- RGT6 WeAct: INJ3/4 em **PC10/PC11** (PB10/11 não expostos nos headers).
- Boot safe: `ecu_sched_outputs_safe_early()` — PA15 JTDI pull-up e PE\* LOW no arranque.

## Ver também

- **`docs/hw/README.md`** — índice de hardware: escopo, autoridade e status de cada documento.
- **`docs/hw/stm32h562_ref.md`** — memória, registradores e periféricos do MCU.
- **`docs/errata_stm32h562.md`** — errata ES0565.
- Documentos **históricos** de placa (TLE8888, placa v1/v2, esquemático ASCII em `docs/wiring_diagram.md`) não descrevem o hardware atual e estão marcados no cabeçalho; não use esses arquivos para pinos.
