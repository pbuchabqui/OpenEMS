# Sistema de combustível

> **Status:** vigente · validado 2026-11-25 (doc-check + conferência pontual contra o código)

Speed-density em inteiros, calculado a cada 2 ms em `engine_calc_step()` (`src/engine/engine_calc.cpp`). O resultado é um pulso por abertura, em ticks do TIM5, entregue ao scheduler por `ecu_sched_commit_calibration_x10()`. A malha fechada (STFT/LTFT) está em [`closed_loop_fuel.md`](closed_loop_fuel.md); os cortes, em [`protection_system.md`](protection_system.md).

## Arquivos

| Arquivo | Papel |
|---|---|
| `engine/engine_calc.cpp` | Orquestra o passo de 2 ms: MAP estimado, política por estado de sync, pipeline do pulso, commit |
| `engine/fuel_calc.cpp` | REQ_FUEL, base speed-density, correções CLT/IAT, dead time, ΔP, curva S, 2 inclinações, AE, DFCO, proteção de duty, EOI |
| `engine/fuel_trim.cpp` | STFT, LTFT multiplicativo e aditivo, LEARN para a VE |
| `engine/map_estimator.cpp` | MAP: sensor, ou modelo do coletor se o sensor falhar; TPSdot |
| `engine/xtau_autocalib.cpp` | Modelo de filme de parede (X-τ) |
| `engine/quick_crank.cpp` | Partida: detecção de cranking, enriquecimento, prime, afterstart |

## Política por estado de sync

- **FULL_SYNC:** combustível de funcionamento (VE, trims, AE, X-τ).
- **HALF_SYNC em cranking:** batch simultâneo com o pulso de partida (REQ_FUEL × multiplicador por CLT, piso `crank_min_pw_us`), sem VE, STFT nem AE.
- **HALF_SYNC fora de cranking, flood clear, proteção ou sem sync:** injeção cortada. A centelha continua nos casos em que só o combustível é cortado.

## Pipeline do pulso (FULL_SYNC)

1. **Base:** `REQ_FUEL × VE × MAP / 101,325 kPa × T_ref / T_iat`, dividido pelo λ alvo e multiplicado por `1 + (STFT + LTFT)`. A pressão barométrica não entra: no mesmo MAP o cilindro recebe o mesmo ar em qualquer altitude.
2. **Correções de calibração:** CLT e IAT em Q8, limitadas a 0,25×–2,0×.
3. **LTFT aditivo:** offset em µs sobre o fluxo líquido, para pulsos pequenos.
4. **X-τ:** compensação do filme de parede com X e τ pela tabela de CLT. Fica desligado em cranking e é zerado no DFCO e sempre que a máscara de injeção está ativa (rev limit, lambda, boost, duty, ETB), porque nesses casos nada chega à parede.
5. **Limite de queda** (`fuel_pw_drop_max_us`), **AE/DE** pelo TPSdot e **rampa de retorno do DFCO**.
6. **Por abertura** (sequencial = 1, presync = 2 por ciclo): ΔP sobre o fluxo do ciclo, depois a correção de 2 inclinações e a curva S sobre o fluxo de cada abertura, e por fim o dead time, que nunca é escalado.

O laço entrega ao scheduler dois pulsos por abertura: o do modo de injeção em vigor e o do outro modo. O par e o commit vão juntos, numa única seção crítica (`ecu_sched_commit_calibration_pair_x10`, usada pelo `engine_calc`); com duas chamadas separadas (`ecu_sched_set_inj_pw_pair` + commit) a ISR podia ver o modo novo com o pulso velho entre elas. A ISR do dente troca presync ↔ sequencial no gap, antes do próximo tick de 2 ms, e escolhe o pulso pelo modo em vigor ao armar o injetor (`inj_pw_ticks_now`). Sem isso, um injetor armado nessa janela saía com metade ou o dobro do combustível.

O pulso final é limitado a 100 ms. No scheduler, cada abertura ainda é limitada a 90 % do intervalo entre aberturas.

## Não linearidade do bico

- **2 inclinações** (`apply_injector_two_slope`): abaixo de `inj_small_pulse_break_us` o bico rende `inj_small_pulse_rate_q8 / 256` da vazão nominal. Zero em qualquer um dos dois desliga.
- **Curva S** (`apply_injector_scurve`): eficiência de entrega em função do tempo comandado.

As duas valem para uma abertura. Em presync o fluxo do ciclo é dividido em duas aberturas antes de aplicá-las: 800 µs de fluxo são duas aberturas de 400 µs, e não uma de 800 µs.

## Derivada do TPS (TPSdot) para AE e detecção de transiente

`map_estimator.cpp` mede o TPSdot entre a amostra mais nova e a mais antiga de um anel de 32 amostras a 2 ms (janela de 62 ms). Um passo de 0,1 % vale 1,6 %/s, abaixo do limiar de AE (3 %/s). A janela anterior de 4 amostras (6 ms) dava 16,7 %/s por passo, então ruído de 1 LSB no pedal disparava enriquecimento e era classificado como transiente médio.

Com o sensor válido, `map_estimator` devolve o sensor. O modelo do coletor não é calibrado e, misturado ao sensor em transiente, errava 1,5 a 2,2 vezes mais que o sensor cru contra a planta de `test/sim/manifold_plant.h`; ele só assume com o sensor inválido (e então deriva, ver `make precision-test`). Medido em combustível (`make precision-test`, tip-in 10→60 % e tip-out 60→10 % a 2000 rpm, pulso a pulso contra o MAP verdadeiro da planta): passthrough com erro rms de 1,6 a 1,8 % e máximo de 6,7 a 9,3 %; a mistura antiga, 2,7 a 2,9 % e 11,7 a 15,5 %. Isso é planta simulada, sem pulsação de admissão e sem motor. Também testei, na mesma planta, uma ponderação no estilo do IAW 4SF (`w·MAP instantâneo + (1−w)·MAP filtrado`, filtro de 10 a 100 ms): o erro cresce monotonicamente ao reduzir `w`, tanto contra a pressão no instante quanto 7 ms depois, e o filtro só tira 0,3 kPa de ruído estacionário (abaixo do passo de 1 kPa do sensor); por isso o sensor puro foi mantido. Estudo offline com a cadeia real do MAP (ADC por dente → IIR do driver `iir(…,3,10)` a 12 amostras por volta → truncagem para kPa em `engine_calc`) e pulsação física na planta; o RC do hardware (R67/R68/R69 + C36, cerca de 0,08 ms) é desprezível e a resposta do elemento sensor (1 ms) é suposição. O erro é medido em MAP, contra a pressão do evento de admissão que cada pulso alimenta, no tick que trava o pulso (último tick de 2 ms antes do SOI, medido no simulador). O lag do IIR depende do rpm (τ de cerca de 17 ms a 800 rpm, 7 ms a 2000, 2,3 ms a 6000). Dois efeitos dominam o tip-in e o tip-out: o horizonte (a pressão no tick difere da do evento: rms de 2,4 a 4,8 % em tip) e a resolução de 1 kPa, que a truncagem em `engine_calc` impõe e que vira 5 a 7 % de pulso em 15 a 20 kPa. Extrapolar pela inclinação até o evento (média de uma janela mais inclinação vezes o horizonte, em 0,1 kPa) reduziu o erro rms de tip-out de 4,2 para 1,3 % (2000 rpm) e de 7,2 para 1,3 % (6000 rpm), e de tip-in de 7,5 para 2,9 % a 6000 rpm; a 800 rpm o tip-in piorou (4,1 para 4,4 a 4,7 %). Com a mesma extrapolação, truncar para kPa deixa o tip-out de 6000 rpm em 5,5 % rms contra 1,3 % em 0,1 kPa. A mistura estilo IAW só ajudou quando deu mais peso ao sinal por dente (mais rápido que o IIR), e a orientação do ângulo `9974` é desconhecida. Em regime nenhuma política passou de 0,6 % exceto o sensor por dente puro (cerca de 2 % por causa da ondulação). No domínio do combustível, pela cadeia completa (AE padrão não calibrado e X-τ ligados, oráculo com AE desligado e pressão do evento), o ganho do preditor não se mantém: a 2000 rpm o tip-in ficou pior (rms 9,9 a 11,9 % contra 7,7 % de hoje) e o tip-out empatou (3,4 % sem AE contra 3,75 % de hoje); a 6000 rpm o preditor sem AE chegou a 2,6 % (tip-in) e 1,5 % (tip-out) contra 11,2 % e 5,7 % de hoje, mas com o AE padrão ligado ele piora (13,4 % e 8,4 %). O preditor e o AE se sobrepõem, e o AE padrão e o X-τ reagem ao MAP adiantado; ele só pode entrar com o AE e o X-τ recalibrados em motor. Por isso o MAP chega à multiplicação do pulso (`calc_fuel_pw_us_default_fast`, parâmetro `map_kpa_x10`) com 0,1 kPa, a resolução do sensor, quando o sensor está saudável; as consultas de tabela (VE, λ, trims) e a estimativa em falha continuam em kPa inteiros. O preditor por inclinação não está no firmware e só entra com o AE recalibrado em motor; o IIR do driver continua até haver captura real do MAP em motor.

**Janela angular de MAP (`map_window`, opt-in, desligada por padrão).** A janela de cada cilindro abre no TDC de admissão dele em ângulo de motor (ângulo do gatilho + `trigger_tooth0_engine_deg`, a mesma referência do escalonador, e `kFiringOrder` para o cilindro) e dura 180° por padrão. Num 4 cilindros os eventos de admissão se repetem a cada 180°, então a média de 180° cancela a ondulação em qualquer fase e forma, sem `open_deg` por motor: o deslocamento `map_window_open_deg` (0 a 179° sobre o TDC de admissão; uma tune antiga com ângulo absoluto de 0 a 719° é reduzida módulo 180 ao carregar, regrave a calibração) fica em 0. O gap do 60-2 deixa 12° sem amostra numa janela por volta, o que deixa até cerca de 7 % da amplitude da ondulação sem cancelar. A janela que abre no meio depois de um re-sync (mais de 18° depois do início) é descartada e só as inteiras contam para o ciclo e para a "última janela". A atribuição dos slots depende de `trigger_tooth0_engine_deg` estar certo, como a ignição: com o offset errado, a média de 180° ainda cancela a pulsação, mas o balanço por cilindro vai para o cilindro errado, e janelas menores que 180° enviesam o MAP. O combustível, com `map_window_use_for_fuel=1`, usa a última janela fechada (idade média de 90° a 270°) e não a média dos 720°. Em transiente isso atrasa mais que o IIR do driver (estudo acima), então só vale ligar com ondulação medida em motor.

**Sinal de TPSdot (AE e anti-jerk).** Com `etb_harness_present=1`, o `tpsdot` vem da lâmina do ETB (`etb_tps_pct_x10`), que é o que muda o ar; sem harness, do pedal (`app_pct_x10`). Com falha do TPS do ETB o driver publica 0 para a lâmina, o que congelaria o `tpsdot` em 0 e calaria o AE sem aviso; nesse caso `engine_calc` usa o pedal. O padrão do projeto é `etb_harness_present=0` (ver `docs/output_contract.md`), então isso só vale ao ligar o harness.

Consequência para a calibração: depois de um degrau rápido o TPSdot fica não nulo por até 62 ms (antes 6 ms), então o adder de AE atua por mais tempo. As tabelas `ae_pw_adder_us` e `ae_de_pw_us` precisam ser reafinadas com motor.

## Autoridade do LTFT

O LTFT multiplicativo é limitado a ±25 % em RAM, mesmo que `ltft_mult_clamp_pct_x10` peça mais: a NVM guarda cada célula em int8 de 1 %, limitado a ±25. O LTFT aditivo vai até ±6350 µs (int8 de 50 µs).

## Pendências que dependem de motor

- Tabelas de AE/DE, X-τ, EOI e curva S são valores de partida, não medições.
- Escala do sensor de pressão de combustível (hoje 0–2,5 bar) e `fuel_press_nominal_bar_x1000`.
- Pressão de combustível lida abaixo de 5 % do fundo de escala (raw < 205, 0,25 V de um transdutor 0,5–4,5 V) vira
  "sem leitura válida" (pressão 0) e o ΔP não corrige (fator 1,0). Não é falha de sensor: a falha (janela 50–4050) corta
  combustível acima de 500 RPM (`fuel_rail_cut`). Sem esse piso, um sensor ausente com o pino flutuando enriquecia até
  2,45× e o PW oscilava. Em bancada o modo bancada (`B`) fixa 3,0 bar.
- Dead time por tensão abaixo de 9 V (a tabela fica plana).
