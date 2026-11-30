# Plano: INJ e IGN por output compare de hardware (padrão OEM)

> **Status:** histórico — plano executado e integrado ao main em 2026-11-30 por decisão do usuário, antes da medição em bancada (o A/B continua pendente); o texto abaixo é o plano original. Fonte atual do comportamento: src/engine/ecu_sched.cpp e docs/pipeline_motor.md.


## Contexto
Hoje INJ e IGN saem por escrita BSRR dentro da ISR do TIM5, a mesma do CKP (`src/engine/ecu_sched.cpp:1271`). A borda espera a ISR em curso: medido no T7b, até ~17–21 µs na ISR do gap, ≈ 1° a 8500 rpm. As ECUs de referência acionam bobina e injetor pelo hardware de comparação:
- IAW 4SF: IGN em CAPCOM CC16–19, INJ em CC28/29/22/23 [I forte] (`iaw4sf_re/FUNCIONAMENTO_IAW4SF.md:39-40`);
- MS42: bobinas em CC6–CC11 [V nos registradores, toggle inferido] (`ms42_re/REPORT.md:69-71`).

Decisão do usuário: implementar **IGN e INJ** por hardware numa única branch, `hw-oc-outputs`, a partir do `main` atual. Integrar ao `main` só com ganho medido em bancada (guardrail do CLAUDE.md), e com decisão separada para IGN e para INJ.
Base: o `644cd0b` (branch remota `claude/brave-darwin-q2atgc`), portado à mão com as correções abaixo.

## Princípio (decisão do usuário)
**INJ e IGN têm prioridade de timer e de pino sobre todos os demais periféricos.** Quando houver conflito, o outro periférico muda: ADC, EWG, VVT, SWO, leitura do ARM. Nos limites fixos, CKP/CMP continuam no TIM5 (PA0/PA1, base de tempo do motor pelo CLAUDE.md) e USB, SWD e CAN não mudam. O princípio vai para o `docs/hw/pinout.md` no commit 3.

Consequências:
- **INJ no TIM2**, o único 32 bits livre (o TIM5 é a base de tempo e só tem saídas em PA0–PA3). O pulso de injeção chega a 100 ms, então 32 bits importam mais na INJ do que na IGN.
- **IGN no TIM1**: o melhor 16 bits, com MOE, mesmo clock e PE9/11/13/14 juntos. Na IGN o 16 bits só limita a antecedência do PREARM (< 1,05 ms), que fica em 100 µs.
- Pinos escolhidos pelo critério de segurança antes do de conveniência: sem pull-up no reset nos injetores sempre que houver alternativa (PA5 em vez de PA15). O TIM2_CH2 só existe em PA1 (CMP) e PB3, então a INJ2 fica no PB3.
- Periféricos que perdem pino ou timer e passam a ter outro destino: KNOCK → PA7, FUEL_PRESS → PA6, EWG (diferido) fica sem o TIM2 e o PB10 (quando for montado, outro timer, a definir), SWO é perdido, a leitura do ARM vai para o PE15.
- RGT6 (fora da carrier) é **exceção ao princípio**: INJ1/2 em PA15/PB3 no TIM2, INJ3/4 em BSRR, mapa sem mudança. Ter as 4 no TIM2 exigiria os canais 3 e 4 em pinos de ADC (não verificado no `RG.json`). Fica fora, a menos que o usuário peça.

## Regras de construção
- **Dois interruptores independentes:** `EMS_OUT_HW_OC_IGN` e `EMS_OUT_HW_OC_INJ` (padrão 0). Cada um escolhe, **nos mesmos pinos**, entre AF/compare e GPIO/BSRR para o seu grupo. IGN pode ir ao `main` sem INJ.
- **Sem seletor de mapa:** a branch carrega o mapa novo de pinos do VGT6. `docs/hw/pinout.md` e `docs/hw/interface_vgt6_nets.md` descrevem esse mapa e são atualizados (com data) **no mesmo commit** que move cada pino.
- **Canal sem timer = BSRR:** a tabela por canal marca "sem timer" onde o pino atual não é canal de timer. Ligar um interruptor nunca põe em AF um pino que não é canal.
- **Matriz de build em cada commit 1–4:** `firmware-vgt6` e `firmware-rgt6` com `WERROR=1`, `host-test WERROR=1` e `host-test-vgt6`, nas combinações IGN/INJ = 0/0, 1/0 e 1/1.

## Ordem de commits
0. **Plano no repositório:** `docs/output_compare_plan.md` na branch `hw-oc-outputs`, com o conteúdo deste plano e a linha `> **Status:** historico · ...` (plano de branch, não descreve o firmware do `main`), passando no `make doc-check`.
1. **`src/hal/out_oc.h`** (header-inline, generaliza o `coil_oc.h`), modelo de host e os dois interruptores.
   - Tabela por canal `ECU_CH_*` → `{timer, canal, AF, pino, 16/32 bits}` ou "sem timer".
   - Neste commit, no VGT6, a IGN4 (ainda em PE15) e as INJ1–4 (ainda em PE0/2/4/6) ficam "sem timer"; no RGT6, a IGN tem TIM8 em PC6–9 AF3, INJ1/2 têm TIM2 em PA15/PB3 AF1, INJ3/4 ficam sem timer.
   - Já neste commit, porque o RGT6 usa TIM2: `static_assert(!EMS_EWG_POPULATED)` quando `EMS_OUT_HW_OC_INJ=1` (nas duas placas) e a ordem do init do TIM2 em `src/hal/stm32h562/timer.cpp:70` (não pode desfazer o `out_oc_hw_init`).
   - Offset e janela de antecedência **por largura de timer** (o `644cd0b` guardava o offset em `uint16_t`, que não serve para o TIM2).
   - `out_oc.h` inclui `hal/regs.h`: só pode ser incluído por `ecu_sched.cpp` (que já está no allowlist) e por arquivos da HAL, nunca via `out_pins.h`. Rodar `make lint-includes LINT_PHASE=B LINT_ERROR=1`.
   - `out_oc_hw_init` **ainda não é chamado no boot**. Com os interruptores em 1, os builds deste commit são só de compilação.
   - `out_oc_arm`: escreve o CCR com o canal em force e depois põe o modo on-match. Máscara de OCxM com os 4 bits.
   - `out_oc_force` e `out_oc_pin_level` (IDR).
   - `out_oc_hw_init`:
     - TIM1/TIM8 com PSC=3, ARR=0xFFFF e MOE; TIM2 com PSC=3 e ARR=0xFFFFFFFF;
     - canais em force-inactive;
     - offset TIMx−TIM5 medido com colchete de leituras;
     - checagem de PPRE1 == PPRE2 (`RCC_CFGR2`); se falhar, tudo fica em GPIO;
     - troca para AF sem glitch (ODR LOW, OCxREF LOW).
   - `static_assert`s de pino e AF por placa (AFs conferidas no `STM32H562VG.json`/`RG.json`).
2. **Scheduler (`src/engine/ecu_sched.cpp`**; evt_insert, arm e dispatch continuam aqui)
   - Do `644cd0b`: `SchedEvent{key, timestamp, phase}`, PREARM 100 µs antes → `out_oc_arm` → COMMIT/COMMIT_HW na borda, com espera limitada.
   - Canal ocupado ou antecedência fora da faixa → COMMIT por software, com contador `skip`. Um pulso de injeção menor que 100 µs também cai em `skip`, porque o OFF encontra o canal ocupado. Isso é esperado.
   - `out_oc_hw_init` é ligado no boot **depois** do `ECU_Hardware_Init` (`src/main_stm32.cpp`). Os únicos chamadores de `out_pins_hw_init`/`ecu_sched_outputs_safe_early` são de boot (`startup_stm32h562.cpp:53`, `main_stm32.cpp:299/330`, `ecu_sched.cpp:633`). Conferir que nenhum roda depois e desliga o OC em silêncio.
   - **Remoção da fila (`evt_remove_at(i, modo)`)**, um helper único para `evt_drop_one_assert`, `purge_events_for_cyl_mask`, `purge_ign_keep_active_spark`, `end_active_outputs_on_time`, `clear_all_events_and_drive_safe_outputs` e os helpers de teste:
     - Evento **não armado** no hardware (PREARM, COMMIT por software, ou COMMIT_HW que não é o atual do canal): só sai da fila, sem tocar no pino.
     - Evento **armado** (COMMIT_HW com o canal ocupado e o mesmo `ts`):
       - "já correspondeu" = o IDR mostra o nível-alvo ou `(int32_t)(TIM5_CNT - ts) >= 2` (mesma margem da espera do COMMIT; o offset é ±1 tick) → registra a transição;
       - não correspondeu, e é um assert (ON/DWELL) → força LOW;
       - não correspondeu, e é um de-assert (OFF/SPARK) → só cancela nos caminhos que levam ao estado seguro (purga, clear). Os caminhos que **mantêm** (`purge_ign_keep_active_spark`, `end_active_outputs_on_time`) o deixam armado.
     - Nunca restaura HIGH. **Nunca solta uma bobina carregando antes da hora:** soltar no meio do dwell daria faísca em ângulo errado, e no injetor um pulso curto.
   - A fila passa a ser ordenada por `key` (ts−100 µs no PREARM, ts no COMMIT). Por isso "manter o 1º SPARK" (`purge_ign_keep_active_spark`) e o teste de de-assert em fila (`end_active_outputs_on_time`) passam a escolher pelo menor **`timestamp`**, não pela posição na fila.
   - **Retaguarda pela verdade do pino:** `ecu_sched_watchdog_poll` (SysTick 1 ms) lê o IDR dos 8 canais. Saída em HIGH sem `g_dwell_arm_tick`/`g_inj_open_tick` em 2 polls seguidos → força LOW e soma em `orphan`. Os ticks de armamento não são marcados no PREARM.
   - `purge_ign_keep_active_spark`: "carregando" = `g_dwell_arm_tick` ou o pino em HIGH.
   - Contadores por canal `armed`, `miss`, `skip` e `orphan`, mais o mapa de canais que estão de fato no comparador, num comando próprio `'o'` (129 bytes; `'l'` zera). O `'D'` (tamanho fixo no dashboard) e o `'k'` (41 bytes, lido pelo `tools/isr_diag.py`) não mudam. Leitura: `tools/isr_diag.py --oc`; doc: T7b2 do `docs/bench_test_manual.md`.
   - Testes: `test/test_out_oc.cpp`, registrado em `run_all.cpp` e `suite_registry.h` (o host usa as tabelas do RGT6: TIM8 para IGN; TIM2 para INJ1/2; INJ3/4 sem timer). Casos:
     - borda no tick exato, para IGN e INJ;
     - fallback por canal ocupado e por antecedência curta;
     - canal sem timer;
     - cada caminho de purga/clear com ON/DWELL armado;
     - SPARK/OFF cancelado depois da correspondência e antes do COMMIT → LOW, nunca volta a HIGH;
     - com OC de hardware, descartar o 2º SPARK do multi-spark com a bobina carregando → a bobina fica HIGH até o SPARK armado disparar no tick;
     - evento atrasado e nunca armado, descartado → nenhuma transição registrada;
     - COMMIT perdido → solto em ≤ 2 polls;
     - inibição de INJ e de IGN;
     - prime pulse e `ecu_sched_test_pulse_*`;
     - com os interruptores em 0 → mesmas bordas e pinos que o BSRR de hoje.
   - `make precision-test` com o modelo ligado, mais o caso de latência de 20 µs na ISR do gap (erro de faísca e de largura de pulso).
3. **Pinos da IGN no VGT6:**
   - IGN4 `PE15` → `PE14` (TIM1_CH4 AF1). O `PE15` em AF1 é `TIM1_BKIN`: era o defeito do `644cd0b`.
   - A leitura do ARM na carrier passa para o `PE15` (GPIO).
   - A tabela do VGT6 ganha TIM1 em PE9/11/13/14.
   - `src/hal/out_pins.h`/`.cpp`; `test_out_pins_vgt6.cpp` no `host-test-vgt6` (PE14 AF1, PE15 fora); docs de pinout e nets.
4. **Pinos da INJ no VGT6 (TIM2, 32 bits):**

   | Saída | Pino | AF | Custo |
   |---|---|---|---|
   | INJ1 | **PA5** | TIM2_CH1 AF1 | era o KNOCK (ADC1_INP19, DNP na carrier). O **KNOCK vai para PA7 = ADC1_INP7**, só no VGT6 (detalhes de ADC abaixo). PA5 é escolhido em vez de PA15 porque não tem pull-up de JTDI no reset: injetor ativo em nível alto, então o pino mais seguro vence. |
   | INJ2 | PB3 | TIM2_CH2 AF1 | perde o SWO (não habilitar trace SWO no debugger) |
   | INJ3 | PB10 | TIM2_CH3 AF1 | ocupava o EWG (diferido) |
   | INJ4 | PC4 | TIM2_CH4 AF1 | FUEL_PRESS → **PA6 = ADC2_INP3**, só no VGT6 (`#if EMS_BOARD_IS_VGT6`; no RGT6 o PA6 é o PWM do ETB). `adc.cpp:113` (SQ3), `:280` (analógico), `:326` (SMPR); o índice 2 do DMA não muda. |

   - O conflito com o EWG é no timer inteiro (PWM de 10 kHz no TIM2). A guarda já entrou no commit 1.
   - **ADC (só VGT6, `#if EMS_BOARD_IS_VGT6`):**
     - `adc_init` (`src/hal/adc.cpp:266-281`) deixa de pôr PA5 e PC4 em analógico e passa a pôr PA6 e PA7;
     - SQ2 **e** o SQ4 duplicado (`:100`, `:102`) passam de INP19 para INP7 (KNOCK);
     - SQ3 do ADC2 (`:113`) passa de INP4 para INP3 (FUEL);
     - SMPR ajustado (`:305`, `:326`);
     - canais 3, 7 e 18 explicitamente single-ended. O `DIFSEL` hoje é só lido (`:447`), então fica no reset, que é 0. O PA5 é INN18 (negativo do TPS) e o PA7 é INN3 (negativo do FUEL), então escrever `DIFSEL` = 0 explicitamente impede que uma mudança futura ligue o modo diferencial com uma saída de injetor no negativo.
     - `adc_init` também é chamado de novo em runtime (`adc.cpp:409`) e por `sensors.cpp:717`. O caminho do VGT6 nunca pode tocar nos pinos de INJ.
     - `static_assert`s nas constantes de pino/canal do ADC do VGT6 dentro do `adc.cpp`, verificados pelo `firmware-vgt6 WERROR=1` (o `host-test-vgt6` não compila o `adc.cpp`).
     - No RGT6 o ADC não muda: PA5 continua sendo o KNOCK e PA7 o EWG DIR.
   - **Donos dos pinos (VGT6, depois do commit 4)**, a registrar no `pinout.md`:

     | Pino | Dono | Quem configura | Quando |
     |---|---|---|---|
     | PA5, PB3, PB10, PC4 | INJ1–4 | `out_pins_hw_init` (GPIO LOW), depois `out_oc_hw_init` (AF1) | Reset_Handler / openems_init; OC depois do `ECU_Hardware_Init` |
     | PE9/11/13/14 | IGN1–4 | idem (AF1 do TIM1) | idem |
     | PE15 | leitura do ARM | GPIO de entrada | boot |
     | PA6, PA7 | FUEL, KNOCK | `adc_init` (analógico) | boot e re-init |
     | PB10 | — | `tim2_pwm_init` (EWG, `timer.cpp:155`) **não pode rodar**: a guarda `EMS_EWG_POPULATED` impede | — |

     Grep obrigatório no commit 4: toda escrita de MODER/AF/analógico em PA5, PB3, PB10, PC4, PA6, PA7, PE14 e PE15 em `src/`.
   - Docs no mesmo commit: tabela de ADC do `docs/hw/pinout.md` separada por package (hoje diz "comum"), `docs/hw/interface_vgt6.md:90` e `docs/hw/interface_vgt6_nets.md:96` (KNOCK → PA7), `docs/hw/interface_vgt6_nets.md` (FUEL → PA6, INJ1–4).
   - A tabela do VGT6 ganha TIM2 nas INJ1–4 (`test_out_pins_vgt6.cpp` no `host-test-vgt6` confere PA5/PB3/PB10/PC4 AF1).
   - Por que TIM2 e não TIM4 (PD12–15): 32 bits sem volta de contador num pulso de até 100 ms, mesmo clock do TIM5, sem mexer no VVT.
5. **Medição de INJ:** um modo de largura de pulso no `tools/ign_jitter.py` (não um script novo), que mede o p99 e o máximo de |largura medida − comandada| por canal. Roteiro T7e no `docs/bench_test_manual.md`, com status "medida em bancada: ainda não feita".

**Verificação final da branch (não é commit):** `make ci-local` e a matriz completa de build.

## Bancada (depois da branch) e critério para o `main`
- Jumpers nos pinos novos (IGN4 em PE14; INJ em PA5/PB3/PB10/PC4; FUEL em PA6; KNOCK em PA7, DNP) e o scope do estimulador religado a eles, **uma vez**.
  - Se a carrier estiver montada, cortar ou levantar as ligações antigas antes (PE15 → IGN4, PE14 → divisor do ARM, PE0/2/4/6 → INJ).
  - (Plano original: "não gravar imagem do `main` na bancada com jumpers". Depois da integração o `main` já usa o mapa novo; a imagem que casa com a fiação antiga é o histórico anterior à integração.)
  - Só WeAct + estimulador: basta mudar os fios do scope.
- Três imagens: IGN/INJ = 0/0 (linha de base), 1/0 e 1/1. Rodar T7b (`'k'`: custo de ISR, já que o despachador acorda duas vezes por borda), T7c, T7d A/B e T7e.
  - A calibração do scope precisa dar ≤ 1 µs para o T7e, senão usar o analisador externo.
  - **Uma corrida só vale** se o flag "OC ativo" do grupo estiver em 1 e, por canal, `armed` subir e `skip`/`armed` ficar pequeno. Senão a imagem rodou BSRR sem avisar.
- **Integrado ao `main` por decisão do usuário (2026-11-30), sem esperar a medição**, como exceção ao guardrail do CLAUDE.md. O A/B abaixo passa a ser validação, não critério de entrada: IGN deve mostrar o erro de faísca caindo (corrida B, p99/máx da A) com `miss` = `orphan` = 0; INJ, o p99/máx da largura caindo com `orphan` = 0 (ganho esperado de poucos µs, pode não ser mensurável). Se a medição contradisser, os interruptores `EMS_OUT_HW_OC_IGN/INJ` voltam a 0 e as branches `oc-modo-sw-bsrr` (0/0) e `oc-modo-so-ign` (1/0) trazem os outros dois modos como padrão.
- No commit de integração: `docs/pipeline_motor.md`, `docs/ignition_system.md` / `docs/fueling_system.md` e `tools/doc_facts.txt` ("OC não usado", "PE15 = TIM1_CH4").

## Fora de escopo
Edição do PCB da carrier (`hardware/interface_vgt6`; na bancada, jumpers), BKIN (a carrier já corta por `OE#`), sincronização por ITR (o offset medido dá ≤ 16 ns), injeção por hardware nos canais 3/4 do RGT6 (PC10/PC11 não têm timer).
