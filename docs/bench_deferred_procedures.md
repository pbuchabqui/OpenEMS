# Procedimentos de bancada — itens diferidos da análise de 2026-11-25

> **Status:** vigente · validado 2026-11-26 (referências conferidas contra o código; execução em bancada PENDENTE)

Este documento define os protocolos de bancada para os itens que a análise linha-a-linha
de `src` (2026-11-25) marcou como **diferidos por dependerem de medição real, confirmação
de silício ou decisão de desenho** — não resolvíveis só por leitura de código. Complementa
o `docs/bench_test_manual.md` (T0–T10): usa o mesmo material, ligações e setup (§1–§5 daquele
manual) e acrescenta os ensaios B1–B8 abaixo.

**Regra de ouro (`CLAUDE.md`):** código ganha de documento; valor de registrador, mapa de
memória e revisão de silício confirmam-se no `stm32h562xx.h` oficial da ST / RM0481, não em
doc do repo. Cada ensaio indica exatamente que alteração de código ele autoriza (ou não).

## 0. Âmbito, segurança e setup comum

- **Placa:** WeAct STM32H562 **VGT6** (LQFP100). Estimulador `tools/stm32_bench` (WeAct H562RGT6)
  ou `tools/esp32_combined`. **Sem atuadores**: INJ/IGN/ETB são GPIO 3,3 V para o scope/analisador.
  Nada de bobina, injetor ou motor nesta bancada (`CLAUDE.md`, manual §1).
- **Antes de tudo:** registrar a revisão do silício (`REV_ID` em `DBGMCU_IDCODE`, manual §1.1).
  Os ensaios de flash/ADC assumem **Rev X**; Rev A/Z muda endurance e comportamento — parar e avisar.
- **Setup base:** manual §2 (compilar/gravar `make firmware-vgt6` + DFU), §3 (ligações), §4
  (gerador), §5 (dashboard + modo BENCH). Fechar o dashboard antes de usar scripts seriais
  (`tools/diag/bench_check.py`, `tools/isr_diag.py`) — a porta é exclusiva.
- **Comandos seriais de diagnóstico usados aqui** (1 byte, manual §3/§7): `'m'` = ADC cru dos
  8 canais do ADC1 (8×u16: MAP, MAF_V, TPS, KNOCK, APP1, APP2, ETB_TPS1, ETB_TPS2); `'n'` =
  registradores ADC1 (8×u32); `'j'` = medição da errata de flash (14 bytes); `'k'` = latência
  ISR/ICACHE (41 bytes, `tools/isr_diag.py`); `'r'` = snapshot tempo real (86 bytes).
- **Registro:** para cada ensaio anotar data, commit do firmware, revisão do chip, valores
  medidos, captura (scope/analisador) e veredito. Modelo em `docs/bench_report_template.md`.
- **Critério de aceitação geral:** um ensaio só autoriza a alteração de código que ele testa
  quando o resultado é **repetível** (≥ 3 execuções coerentes) e o critério de passagem abaixo
  é satisfeito. Resultado ambíguo → não alterar código; investigar mais.

---

## B1 — GPDMA CTR1: teste de padrão conhecido (HAL-1) — DECISIVO

**Item diferido:** a macro `GPDMA_CTR1_HALFWORD_TO_HALFWORD_INC_DEST` (`src/hal/stm32h562/regs.h`)
vale `(1<<0)|(1<<16)|(1<<19)`. No layout GPDMA do IP U5/H5 (SDW[1:0]@0, DDW[1:0]@3, SINC@16,
DINC@19 — CMSIS `stm32h562xx.h` / AN5593) isso é SDW=halfword, **DDW=byte**, **SINC=1** (fonte
incrementa), DINC=1 — contradiz o nome da macro e o comentário de `src/hal/adc.cpp` ("CSAR
constante; só incrementa o destino"). Se o layout estiver certo, o DMA do ADC está errado.
**Mas a captura de MAP na bancada aparentemente funciona** — tensão a resolver antes de tocar no código.

**O que o GPDMA alimenta:** ADC1 → `g_adc_secondary_raw[8]` (MAP/TPS/APP/ETB, lido por `'m'`);
ADC2 → `g_adc2_raw[5]` (CLT/IAT/FUEL/OIL/VBATT). Ambos usam a mesma macro (`gpdma_arm`,
`src/hal/adc.cpp`). O erro, a existir, corrompe os dois.

**Hipóteses:**
- H0: a macro está correta para este silício (layout diferente do assumido) → ADC lê certo.
- H1: a macro está errada (SINC=1, DDW=byte) → ADC lê lixo (fonte a caminhar, destino em bytes).

**Material:** setup base + multímetro/scope no pino do ADC + DAC do estimulador (`DAC1`/`DAC2`,
código cru 12 bits; `DAC1`→PA4 do gerador→PA3 da ECU=MAP; `DAC2`→PA5→PA4=TPS).

**Procedimento:**
1. Gerador parado (RPM 0), modo BENCH ligado (simula CLT/IAT, mas MAP/TPS ficam reais).
2. Aplicar `DAC1 2048` (meia escala) e `DAC2 1024`. Medir com multímetro a tensão real nos
   pinos PA3 e PA4 da ECU (o buffer do DAC pode não chegar aos trilhos — manual do stm32_bench,
   "a validar" §3). Calcular o código ADC esperado: `raw_esp = V_pino / 3,3 × 4095`.
3. Ler `'m'` (8×u16). O índice 0 = MAP, índice 2 = TPS (`kAdc1ChMap`, `src/hal/adc.cpp`).
   Comparar MAP/TPS lidos com `raw_esp`.
4. Repetir com vários padrões: `DAC1 0`, `DAC1 4095`, `DAC1 1365`, `DAC1 2730`; e um padrão
   alternado rápido (comutar `DAC1` entre 1000 e 3000 a cada 100 ms) para expor incremento de
   fonte (H1 daria leituras a "caminhar" pela memória, não o valor do canal).
5. Ler `'n'` e confirmar `ADC1_CFGR1` (DMNGEN/contínuo) e que o DMA está ativo; anotar
   `GPDMA_CTR1` real se acessível via debugger (SWD) — comparar com a macro.
6. Repetir para ADC2: aplicar tensão conhecida em PB0 (CLT) via `CLT`/PWM+RC, desligar o modo
   BENCH para ler CLT real, e comparar o raw de CLT (via dashboard/`adc_secondary_read`) com o esperado.

**Passa (H0):** MAP/TPS lidos = `raw_esp` ± 2 counts em todos os padrões, estáveis; sem
caminhamento. ADC2 idem. → a macro está correta para este silício; **não alterar** `regs.h`.
Atualizar `docs/hw/stm32h562_ref.md` com o layout confirmado.

**Falha (H1):** leituras corrompidas/instáveis/caminhamento, ou DDW/SINC divergentes do esperado.
→ confirmar o layout no RM0481 cap. GPDMA + `stm32h562xx.h`; só então corrigir a macro para
`(1<<0)|(1<<3)|(1<<19)` (SDW=HW, DDW=HW, SINC=0, DINC=1) e repetir B1 até passar. Verificar
também `GPDMA_CTR2_REQSEL_ADC1/ADC2` (`regs.h`) contra a tabela de requests do RM0481.

**Segurança:** sem atuadores; só leitura de ADC. Nenhum risco de motor.

**Alteração que autoriza:** correção da macro GPDMA CTR1 (e REQSEL) em `regs.h`, condicionada a H1 confirmada.

---

## B2 — Máscara de erros de flash + REQSEL ADC (confirmação RM0481)

**Item diferido:** `kFlashErrorMask = FLASH_SR_PGSERR | FLASH_SR_WRPERR` (`src/hal/flash.cpp`)
não cobre os restantes flags de erro do SR do H5 (STRBERR/INCERR/etc.). A análise marcou como
BAIXO por depender dos bits exatos do RM0481.

**Procedimento (documental + bancada):**
1. Abrir o RM0481 cap. FLASH (registrador `FLASH_SR`/`FLASH_NSSR`) e listar **todos** os bits
   de erro (W1 para limpar). Confirmar a posição de cada um no `stm32h562xx.h` oficial.
2. Comparar com `kFlashErrorMask`. Anotar os bits em falta.
3. Bancada (opcional, para validar a deteção): provocar um erro de programação controlado
   (p.ex. tentar programar uma flash-word já programada sem erase → PGSERR) e confirmar que
   o firmware o deteta e reporta. **Não** fazer erase/program fora da janela segura (errata
   ES0565: sem flash com motor a girar; manual §1.0).
4. REQSEL ADC: confirmar `GPDMA_CTR2_REQSEL_ADC1=0/ADC2=1` (`regs.h`) contra a tabela de
   requests GPDMA1 do RM0481 (parte do B1 se H1).

**Passa:** máscara cobre todos os bits de erro reais; nenhum bit de status (não-erro) incluído.

**Alteração que autoriza:** alargar `kFlashErrorMask` em `flash.cpp` (e corrigir REQSEL se errado).

---

## B3 — Calibração do fallback model-only de MAP (FUEL-1)

**Item diferido:** com sensor MAP em falha, o fuel usa o modelo de continuidade
(`src/engine/map_estimator.cpp`). Com coeficientes neutros o equilíbrio dá MAP≈61 kPa a WOT
3000 rpm (real ≈95) e ≈10 kPa no idle (real ≈30–40) → mistura pobre. Precisa de medição real
do coletor para calibrar `kMaxFlowMg`/escala de bombeamento, ou decidir fallback alpha-N.

**Material:** setup base + sensor MAP real (ou estimulação MAP fiel) + WBO2 (CAN) para λ +
scope no MAP. **Nota:** o gerador não emula WBO2 (manual §4); para λ é preciso um WBO2 real
no barramento CAN ou instrumentação externa. Sem WBO2, medir só MAP (não λ).

**Procedimento:**
1. **Medir o MAP real** nos pontos de operação: idle (700–900 rpm), 1500/2500/3500/4500/6000 rpm,
   em carga leve (TPS ~10%), média (~40%) e WOT. Registrar MAP (kPa) por ponto. (Com motor real
   isto é a referência; na bancada sem motor, usar o mapa de admissão do simulador
   `test/sim/precision_manifold.cpp` como alvo teórico.)
2. **Forçar falha de MAP** (desligar o fio do MAP / DAC fora de faixa) para o firmware entrar em
   model-only. Ler o MAP estimado (snapshot byte 66–67, `map_fused_kpa`) por ponto.
3. Comparar MAP estimado vs MAP real/alvo. Calcular o erro por ponto.
4. Ajustar `kMaxFlowMg` e a escala de bombeamento (`map_estimator.cpp`) para minimizar o erro
   nos pontos medidos; rever o ΔP linear para √ΔP (física de orifício) e re-medir.
5. **Decisão de desenho (Pedro):** modelo calibrado vs fallback alpha-N (tabela TPS×RPM) vs ambos
   (alpha-N como rede). Se alpha-N: implementar tabela e validar que segue o MAP real em falha.
6. Validar com WBO2 que λ não vai pobre sob carga em falha de MAP (com a proteção lean SEG-10 ativa).

**Passa:** MAP estimado dentro de ±10 kPa do real nos pontos medidos (ou alpha-N segue a tabela);
λ não vai pobre sob carga em falha de MAP.

**Segurança:** ensaio de falha de sensor; sem atuadores na bancada. Com motor real, monitorizar
λ/EGT e abortar se pobre sustentado.

**Alteração que autoriza:** calibração de `map_estimator.cpp` (e/ou fallback alpha-N em `engine_calc.cpp`).

---

## B4 — Confirmação do pull-up NTC e range de CLT/IAT (SEN-4)

**Item diferido:** o range raw fixo de CLT/IAT (100..3800/3900, `src/drv/sensors.cpp`) pode falhar
um NTC saudável a −40 °C (raw ≈3990 > 3800) → fallback 90 °C no arranque a frio. A reta default
pode estar invertida para NTC com pull-up. **Depende do divisor real da placa.**

**Material:** multímetro + fonte de temperatura (ou resistências simulando NTC) + setup base.

**Procedimento:**
1. **Confirmar o hardware:** medir a resistência pull-up de CLT (PB0) e IAT (PB1) na placa
   (desligado). Identificar o NTC real (curva R↔T, p.ex. Bosch 2,5 kΩ @25 °C). Registrar.
2. Calcular o raw ADC esperado a −40 °C, 25 °C, 90 °C, 115 °C com o divisor real:
   `raw = 4095 × R_ntc / (R_ntc + R_pullup)` (NTC ao lado do pull-up, confirmar topologia).
3. Aplicar temperaturas/resistências conhecidas e ler o raw de CLT/IAT (dashboard, ou `'m'` se
   no ADC1 — CLT/IAT estão no ADC2, ler via `adc_secondary_read`/dashboard). Comparar com o calculado.
4. Verificar se a −40 °C o raw fica fora do range 100..3800 → falha espúria. Verificar a direção
   da reta default (raw alto = frio ou quente?) contra o NTC real.
5. Decidir: range raw coerente com a curva/divisor (configurável ou derivado), ou validar
   temperatura convertida em vez de raw; default fail-safe.

**Passa:** NTC saudável a −40 °C não gera fault; a direção da curva bate com o hardware.

**Alteração que autoriza:** range/direção NTC em `sensors.cpp` (e default da página 10), condicionado ao hardware confirmado.

---

## B5 — Recalibração do ADC após deep-power-down (SEN-11)

**Item diferido:** a sequência de recovery do ADC (`src/hal/adc.cpp`) sai de DEEPPWD sem repetir
`ADCAL`. O RM0481 §25.4.2 indica que o fator de calibração se perde em deep-power-down (confiança
média — confirmar no texto). Sem recalibração, offset de dezenas de counts.

**Procedimento:**
1. Confirmar no RM0481 §25.4.2 se DEEPPWD invalida o fator de calibração.
2. Bancada: aplicar tensão conhecida (DAC) num canal ADC; forçar o recovery (falha transitória
   simulada, ou power-cycle do VDDA se acessível); ler o raw antes/depois do recovery.
3. Comparar o offset pós-recovery com e sem `ADCAL` repetido (compilar imagem de teste com recalibração).

**Passa:** offset pós-recovery ≤ 2 counts com recalibração; sem ela, offset significativo confirma o requisito.

**Alteração que autoriza:** repetir `adc_prepare_for_config` (ADCAL) após sair de DEEPPWD em `adc.cpp`.

---

## B6 — Integridade da NVM: power-loss e desenho A/B (P2.1 estrutural)

**Item diferido:** sem setores A/B, sem recuperação ECC, blank-check após erase, migração LEGACY.
O blank-check por leitura pode desencadear ECC em setor parcialmente apagado → exige validação experimental.
**Projeto dedicado, o mais arriscado** (mexe na persistência; risco de brick).

**Material:** setup base + fonte com corte controlado (relé/MOSFET na alimentação, com supervisão)
+ SWD para recuperação + registrador de corrente/tensão. **Corte de energia real supervisionado.**

**Procedimento (por etapas, cada uma com recuperação garantida):**
1. **Baseline:** confirmar que um burn normal sobrevive a power-cycle (sem corte a meio). Ler calibração após reboot.
2. **Corte durante program:** iniciar um burn de calibração (dashboard, motor parado) e cortar
   alimentação a meio do program (janela de ~ms). Reboot. Verificar: ECU arranca? Calibração
   válida (CRC) ou defaults? Há loop de reset (ECC NMI)? Registrar.
3. **Corte durante erase:** mesmo, mas cortar durante o erase do setor. Reboot. Verificar se o
   setor parcialmente apagado é aceite (LEGACY sem CRC) ou causa ECC NMI → loop de reset.
4. **ECC recovery:** se houver loop de reset por ECC, validar o caminho de recuperação (apagar o
   setor afetado no boot e seguir com defaults) — requer firmware com o tratamento ECC implementado.
5. **A/B:** implementar setores A/B com número de sequência + CRC (gravar novo, validar readback,
   só depois apagar velho). Repetir cortes 2–3 em cada fase; confirmar que o boot sempre recupera
   a última calibração válida e que o wear leveling alterna setores.
6. **Endurance:** ciclos repetidos de burn para estimar desgaste (Rev X: ~10 kciclos; Rev A: 1 k).

**Passa:** em todos os cortes, a ECU arranca sem loop de reset e recupera calibração válida ou
defaults seguros; A/B nunca perde a última calibração válida; LEGACY migrado.

**Segurança:** corte de energia supervisionado; ter SWD pronto para re-flash se brick. Sem motor.
Fazer em **branch dedicada** com testes host exaustivos de power-loss antes da bancada.

**Alteração que autoriza:** redesenho da NVM em `flash.cpp` (A/B + ECC + blank-check + LEGACY), validado por esta matriz de cortes.

---

## B7 — Knock: threshold com knock induzido (validação SPK-3)

**Item diferido/validação:** o threshold de evento de knock passou a `>=` (`src/engine/knock.cpp`);
o default 3 significa "3 amostras acima do limiar por janela". Validar a sensibilidade com knock real.

**Material:** setup base + front-end de knock populado (`EMS_KNOCK_HW_PRESENT=1`; na VGT6 de bancada
o piezo pode estar DNP — confirmar) + fonte de knock induzido (atuador de knock calibrado ou
golpe controlado no bloco) + scope no pino do piezo. **Sem motor a girar na bancada sem atuadores.**

**Procedimento:**
1. Confirmar `EMS_KNOCK_HW_PRESENT` e o front-end analógico (piezo + condicionamento) na placa.
2. Com o gerador a simular RPM (janelas de knock abrem em FULL_SYNC+seq), injetar knock induzido
   de amplitude/duração conhecidas, variando RPM (800, 3000, 6000).
3. Ler o retard de knock (dashboard/snapshot) e o contador de eventos. Verificar que bursts curtos
   (1–2 ms) a alto RPM são detetados com `>=` (antes passavam com `>`).
4. Validar o congelamento com sensor morto (SPK-4): curto do piezo à rail → retard não deve ratchetar.

**Passa:** knock induzido detetado consistentemente; sem falso retard com sensor morto; recuperação do limiar sã.

**Nota:** knock real só com motor; na bancada sem motor o knock induzido é mecânico/elétrico simulado.
A validação final de sensibilidade é com motor real (etapa posterior, manual §9).

**Alteração que autoriza:** confirma `>=` e o freeze sensor-morto; eventual ajuste de threshold/limiar adaptativo.

---

## B8 — Perfil de compressão no crank (validação SYNC-2)

**Item diferido/validação:** a banda NOISE adaptativa no crank (`src/drv/ckp.cpp`) evita que o dente
real de compressão (Δ < 0,5×ref) seja descartado → loop de perda de sync em motores de alta compressão.

**Material:** setup base + gerador com perfil de compressão (variação de velocidade intra-volta).
O `tools/stm32_bench`/`esp32_combined` geram RPM constante; para o perfil de compressão é preciso
modular o período do dente dentro da volta (ferramenta a estender, ou motor real com alta compressão).

**Procedimento:**
1. Gerar um perfil CKP com aceleração intra-volta perto do TDC de compressão (dente seguinte com
   Δ < 0,5×ref), a RPM de crank (~150–250 rpm).
2. Verificar que o firmware confirma FULL_SYNC (não entra em loop de drop_sync por contagem 56).
3. Comparar com a banda antiga (r < 0,5) vs nova (r < 0,35 no crank): a nova deve aceitar o dente
   de compressão sem aceitar ruído.
4. Validar que ruído real (Δ muito curto) continua rejeitado.

**Passa:** FULL_SYNC confirmado com perfil de compressão; sem falso sync com ruído.

**Nota:** o perfil de compressão fiel exige motor real ou gerador estendido. Na bancada atual
(RPM constante) este ensaio é parcial; a validação completa é com motor de alta compressão/bateria fraca.

**Alteração que autoriza:** confirma a banda NOISE adaptativa; eventual ajuste do limiar de crank.

---

## Ordem de execução sugerida

1. **B1** (GPDMA) — decisivo, barreira de segurança dos dados ADC; fazer primeiro.
2. **B2** (máscara flash/REQSEL) — documental, rápido, complementa B1.
3. **B4** (NTC) e **B5** (ADC recal) — confirmação de hardware e silício, baixo risco.
4. **B3** (MAP fallback) — calibração, precisa de WBO2/motor ou simulador.
5. **B7** (knock) e **B8** (compressão) — validação, parcialmente limitados sem motor.
6. **B6** (NVM A/B) — projeto dedicado, maior risco; branch + testes host antes da bancada.

## Estado

Todos os ensaios B1–B8 estão **definidos mas não executados**. Os resultados (quando obtidos)
autorizam as alterações de código indicadas; até lá, o código correspondente permanece como está
(macro GPDMA intacta, NVM sem A/B, etc.). Registrar cada execução em `docs/bench_report_template.md`
e atualizar o estado no plano `/home/pedro/openems_plano_20261125.md`.