# Relatório de bancada — WeAct H562 VGT6

> **Status:** vigente · validado 2026-11-30 (doc-check + conferência pontual contra o código)

Copie este arquivo para `docs/bench_reports/AAAA-MM-DD.md` e preencha durante o ensaio. Roteiro e critérios: `docs/bench_test_manual.md`. Não ligue potência (sem bobina, injetor ou motor). Deixe em branco o que não foi medido, em vez de estimar.

## Identificação

| Campo | Valor |
|---|---|
| Data / responsável | |
| Commit do firmware (`git rev-parse --short HEAD`) | |
| Imagem (`openems-vgt6.bin`, sha256 curto) | |
| Chip: marcação da revisão (última linha) | |
| Chip: `REV_ID` em `DBGMCU_IDCODE` (CubeProgrammer) | |
| Rev X confirmada? (se Rev A ou Z: parar e avisar) | ☐ sim ☐ não |
| Instrumento (osciloscópio / analisador), banda e taxa | |
| Gerador (ESP32, commit de `tools/esp32_combined` e saída de `STATUS`) | |
| Porta usada | ☐ USB CDC ☐ UART PA9/PA10 |

## Resumo

| Teste | Resultado | Capturas |
|---|---|---|
| T0 Boot seguro | ☐ passa ☐ falha ☐ não feito | |
| T1 Comunicação | | |
| T2 Sincronismo e RPM | | |
| T3 Ângulo da faísca | | |
| T4 Largura do pulso de injeção | | |
| T5 CMP: sequencial e faísca perdida | | |
| T6 Perda de CKP | | |
| T7 Carga e orçamento do loop | | |
| T8 Teste de saídas | | |
| T9 Reset com o motor girando | | |
| Gate Fase 2: T3 e T4 medidos e sem falhas | ☐ sim ☐ não | |

## Verificações novas desta rodada (correções de 2026-10-21, nunca medidas em silício)

| Item | Como medir | Esperado | Medido |
|---|---|---|---|
| Baud da UART (USART1 em PCLK2) | Analisador em PA9, 115200 8N1 (só se usar a UART) | 115200 ±2 % | |
| Bit rate do CAN (FDCAN em PLL1Q) | Osciloscópio em PB9 com transceptor, ou analisador CAN | 500 kbps, 2 µs por bit | |
| `lambda` no TunerStudio com λ = 1,000 | Frame WBO2 com 1000 mili-λ | 1,000 no gauge | |
| Falha do WBO2 no barramento | Sem frame 0x180 por 1 s; ler 0x401 byte 6 | bit 1 = 1 | |
| Escrita nas páginas 0x0A e 0x0C | `w` pelo envelope | erro (0x84) | |

As três linhas de CAN acima não podiam passar antes do commit `1c21b6f`: os offsets do FDCAN eram os do H7 e nenhum frame entrava nem saía. Se foram marcadas como falha numa rodada anterior, repita-as.

## Verificações novas desta rodada (revisão de 2026-11-10 a 12, só compiladas)

Correções que não rodam no host e nunca foram medidas em silício. O ESP32 não gera CAN: as linhas de CAN pedem um adaptador USB-CAN (`candump`/`cansend`) com transceptor em PB8 (RX) / PB9 (TX). Os índices `D[n]` são do dump `D` (52 × u32, `src/app/ui_protocol.cpp`); os bytes do snapshot estão no § 7 do manual.

| Item (commit) | Como medir | Esperado | Medido |
|---|---|---|---|
| CAN TX: cadência (`1c21b6f`) | `candump` por 10 s, gerador a 3000 RPM | 0x402 ≈ 2/s, 0x401 ≈ 10/s, 0x400 ≈ 38/s. O stack envia no máximo um frame por chamada de 20 ms; 0x400 **não** sai a cada 10 ms | |
| CAN TX: não para (`1c21b6f`) | `candump` por 60 s ou mais | Os três IDs continuam chegando até o fim; nenhum trava depois dos primeiros frames | |
| CAN RX: WBO2 (`1c21b6f`) | `cansend` de 0x180, DLC 3, λ = 1000 (`E8 03 00`) a cada 100 ms | `lambda` 1,000 no dash e status bit 9 (`WBO2_FAULT`) = 0 | |
| CAN RX: ID estendido ignorado (`1c21b6f`) | Mesmo payload com ID estendido `0x06000000` (bits 28:18 = 0x180) e sem o 0x180 padrão | bit 9 volta a 1 em até 1 s | |
| ETB: driver inicializa (`383ec80`) | Com o chicote/ESP32 em PA2/PC5, ligar a placa; teste de saídas `T 0x01` (ENTER) e `T 0x40` com PWM 100 | ACK no `T 0x40` (só sai com o driver READY). O driver compara TPS1 e TPS2 direto (diferença ≤ 12 %): com o ESP32, que gera TPS2 como complemento do TPS1, deixe TPS1 em 50 % no boot. Sem ESP32 nem corpo de borboleta: requer corpo de borboleta | |
| ETB: auto-cal aborta com o motor girando (`77b29fe`) | Só com chicote de ETB: ligar o gerador durante a varredura dos primeiros ~2 s | A lâmina para de varrer e volta à mola; a calibração de flash continua valendo | |
| Boot sem espera por sync (`7fc70b4`) | Gerador parado; desligar e ligar a placa com `bench_check.py` reconectando | Responde em ≈ 1 s (antes: até 5 s) | |
| Bomba no boot (`7fc70b4`) | Scope em PE10 (relé da bomba na VGT6) desde o power-on, gerador parado | HIGH por ≈ 2 s e depois LOW | |
| CLT/IAT na 1ª leitura (`7fc70b4`) | Modo bancada desligado (bit 15 = 0), CLT/IAT do ESP32 em PB0/PB1 fixos; reset e ler o 1º snapshot | Bytes 4 e 5 já no valor estável na 1ª leitura (antes subiam por ~800 ms a partir de −40 °C) | |
| PWM do VVT (`7645dec`) | Sem solenoide ligado: teste de saídas `T 0x30` canal 0 e 1 com 50 %; scope em PB6 e PB7 | Período ≈ 66,7 ms (15 Hz), duty 50 % (antes ~3,8 kHz) | |
| Polaridade do TIM5 só quando muda (`a231ba1`) | 3000 RPM em `FULL`; pelo dash, alterar e restaurar um campo da página 0 (ex.: limite de rotação) 20 vezes com `bench_check.py` rodando | `bench_check` termina `OK`; `D[20]`, `D[23]`, `D[37]` e `D[38]` não mudam | |
| Skip de dentes após parada (`21fe5a5`) | `ckp_skip_pulses_after_gap` = 3 (page0[71]); parar o gerador por **mais de 2 s** (timeout de stall no modo bancada) e religar; repetir 3 vezes | `D[45]` sobe 3 a cada religada; o sync volta a `FULL` | |
| Pulso na troca presync ↔ sequencial (`77dd954`) | Durante o T5 (desligar e religar o CMP a 2000 RPM), scope em INJ1 (PA5 no VGT6) cobrindo a troca de modo | Nenhum pulso com ≈ ½ ou ≈ 2× a largura dos vizinhos (em semissequencial cada abertura tem metade do fluxo, mais um dead time) | |
| Errata do USB OUT (`a231ba1`) | `tools/hil_test/usb_stress.py` com escritas pelo envelope | Nenhuma resposta 0x82 (CRC) nem byte perdido | |
| Falha de clock — **opcional** (`fd890f1`) | Só se der para desligar o HSE sem retrabalho na placa. Gerador a 3000 RPM | Bytes 70–73 (bordas CKP) ficam em 0; `T 0x01` (ENTER) responde NAK; `D[51] & 0x00080040` ≠ 0 (DiagCrit em combustível e faísca); INJ/IGN em LOW. UART e USB continuam respondendo (USART cai para HSI, USB usa HSI48): comunicação viva **não** indica que o teste falhou | |

## T0 — Boot seguro (10 ciclos, gerador a 3000 RPM)

| Ciclo | Borda em IGN1/INJ1 no boot? | Reset espontâneo? | RPM volta em poucos s? |
|---|---|---|---|
| 1 a 10 | | | |

## T1 — Comunicação (`bench_check.py --count 20`)

Linhas OK: ___ / 20. Erros de CRC ou tamanho: ___. Snapshot de 86 bytes: ☐ sim.

## T2 — Sincronismo e RPM (30 s por degrau)

| RPM do gerador | RPM reportado | Erro % (≤ 1) | `tooth` (µs) esperado | `tooth` medido | Estado final | late | drop | clamp |
|---|---|---|---|---|---|---|---|---|
| 200 | | | 5000,0 | | | | | |
| 500 | | | 2000,0 | | | | | |
| 700 | | | 1428,6 | | | | | |
| 1000 | | | 1000,0 | | | | | |
| 2000 | | | 500,0 | | | | | |
| 3000 | | | 333,3 | | | | | |
| 5000 | | | 200,0 | | | | | |
| 7000 | | | 142,9 | | | | | |
| 8500 | | | 117,6 | | | | | |
| Descida 8500 → 200 mantém `FULL`? | | | | | | | | |

## T3 — Ângulo da faísca (modo lâmpada em 10,0°; passa com erro ≤ 0,1°)

Ponto esperado em µs após/antes do dente 0: `graus × T ÷ 6`, com T = 60 ÷ (RPM × 60) s.

| RPM | Saída | Faísca esperada | Tempo esperado (µs) | Tempo medido (µs) | Erro (°) | Dwell (µs) | Dwell estável? |
|---|---|---|---|---|---|---|---|
| 1000 | IGN1 | 10° antes do dente 0 | 1666,7 | | | | |
| 1000 | IGN3 | 170° depois | 28333 | | | | |
| 1000 | IGN4 | 10° antes | 1666,7 | | | | |
| 1000 | IGN2 | 170° depois | 28333 | | | | |
| 3000 | IGN1 | 10° antes | 555,6 | | | | |
| 3000 | IGN3 | 170° depois | 9444 | | | | |
| 3000 | IGN4 | 10° antes | 555,6 | | | | |
| 3000 | IGN2 | 170° depois | 9444 | | | | |
| 6000 | IGN1 | 10° antes | 277,8 | | | | |
| 6000 | IGN3 | 170° depois | 4722 | | | | |
| 6000 | IGN4 | 10° antes | 277,8 | | | | |
| 6000 | IGN2 | 170° depois | 4722 | | | | |

IGN1 e IGN4 trocados? ☐ não ☐ sim (anexar CKP + CMP + IGN1). Modo lâmpada desligado ao final? ☐

## T4 — Largura do pulso de injeção

**Parte A (RPM 0, teste de saídas; passa com ±2 µs):**

| Injetor | Pino | Pedido (µs) | Medido (µs) | Erro (µs) |
|---|---|---|---|---|
| INJ1 | PA5 | 1000 / 5000 / 20000 | | |
| INJ2 | PB3 | 1000 / 5000 / 20000 | | |
| INJ3 | PB10 | 1000 / 5000 / 20000 | | |
| INJ4 | PC4 | 1000 / 5000 / 20000 | | |

**Parte B (3000 RPM, MAP 60, `FULL` + `seq`; passa com ±0,1 ms):**

| Injetor | `pw` reportado (ms) | Largura medida (ms) | Ordem 1-3-4-2 e uma abertura por 720°? |
|---|---|---|---|
| INJ1 a INJ4 | | | |

## T5 — CMP (2000 RPM, `cmp 2`)

Faísca perdida sem CMP (bit 11 = 0): ☐. Voltas até semissequencial: ___ (esperado 60 no modo bancada). RPM e `FULL` mantidos: ☐. `seq` volta após 2 confirmações: ☐.

## T6 — Perda de CKP (3000 RPM)

Tempo até todas as saídas em LOW: ___ ms. Alguma bobina presa em dwell? ☐ não ☐ sim. RPM cai a 0: ☐. Volta por `WAIT_GAP` a `FULL` sem reset: ☐.

## T7 — Carga (8500 RPM, 10 min)

| Contador | Início | Fim | Variação (esperado 0) |
|---|---|---|---|
| `loop2_last` (µs) | | | |
| `loop2_max` (µs, esperado bem abaixo de 2000) | | | |
| `late_event_count` | | | |
| `cycle_schedule_drop_count` | | | |
| `calibration_clamp_count` | | | |
| Resets durante o teste | | | |

## T8 — Teste de saídas (RPM 0)

| Saída | Pulso só no pino certo? | Dwell máx. (≤ 10000 µs) |
|---|---|---|
| INJ1 a INJ4, IGN1 a IGN4 | | |

Sem keepalive por 5 s o teste aborta e as saídas voltam a LOW? ☐

## T9 — Reset com o motor girando (3000 RPM, NRST × 10)

Pulso fora de hora nas saídas? ☐ não ☐ sim. Sincronismo volta toda vez? ☐. Status bit 15 cai (modo bancada é só RAM)? ☐

## Fase 2 — itens além de T0 a T9

| Item | Resultado |
|---|---|
| Sem reset loop nem hard fault após gravar o `.bin` | |
| Latência e jitter das saídas INJ/IGN (BSRR, TIM5_CH3), valor e método | |
| CKP/CMP sintético de 200 a 8500 rpm com perda e retomada de sync (`tools/diag/sync_loss.py`) | |
| USB CDC: enumera, não bloqueia o caminho crítico, RX ≥ envelope (`tools/hil_test/usb_stress.py`) | |
| IWDG: reset em ~0,8 s com laço travado e sem reset com o laço normal | |
| Flash: nenhuma gravação com o motor girando (observar `late`/`drop` ao salvar) | |
| Datalog SD (VGT6): cartão SDHC identificado, `sdlog.py format` feito antes | |
| Datalog SD: 10 min a 100 Hz, `sdlog.py decode` sem lacunas (0 blocos perdidos) e `records_dropped` = 0 | |
| Datalog SD a 1 kHz (`L` com taxa 3): `datalogDrops` = 0 em 10 min e `loop2_max` sem aumento | |
| Datalog SD: `loop2_max` com o log ativo igual ao sem cartão (sem aumento mensurável) | |
| Datalog SD: tirar a energia durante a gravação e religar; o log continua em nova sessão | |
| Taper do ETB (`PROFILE TAPER` no ESP32, APP em 0): a lâmina (`etb_target`) não cai abaixo de `etb_idle_min` até o fim do taper e não há salto na reentrada em marcha lenta; `SLEW` usado e se o sync se manteve | |
| Malha de lambda (WBO2): degrau de combustível de ±10%; o total (STFT + LTFT) segue sem ultrapassagem nem oscilação, o STFT volta perto de 0 e o LTFT guarda a correção (`stft_ki_x1000` = 10) | |
| Malha de lambda: PW abaixo de `ltft_add_pw_threshold_us`: mesma convergência, correção em µs no LTFT aditivo | |

## Falhas e anotações

| # | Teste | O que aconteceu | Captura / log | Ação |
|---|---|---|---|---|
| | | | | |

## Conclusão

☐ Gate da Fase 2 cumprido (T3 e T4 medidos e sem falhas). ☐ Não cumprido: ver Falhas.
Ao fechar, atualize `docs/ROADMAP.md` (Fase 2) e avance para a Fase 3.
