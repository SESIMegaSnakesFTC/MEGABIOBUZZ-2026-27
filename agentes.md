# agentes.md

Contexto compartilhado entre as IAs orquestradas pelo dev (Claude Code, Agy/Gemini e outras). Leia antes de mexer no código. Estado de **2026-11-20**: confira `git log` e `git status` para ver o que já foi commitado.

Regras gerais: `CLAUDE.md` (Claude Code) e `GEMINI.md` (Agy). Descrição do código: `README.md`.

## Projeto
- Robô FTC da equipe Mega Snakes, temporada BIOBUZZ 2026-2027. Código em `TeamCode/`.
- Sem testes automatizados: tudo é testado no robô, pelo Driver Station.
- Versões: FTC SDK 12.0.0, Pedro Pathing core 3.0.0, Pedro Ivy 1.1.1. Escreva código para essas versões.

## Branches (layouts diferentes)

| Branch | O que é |
| :--- | :--- |
| `main` | Competição: `TeleOperados/TeleOp_RED` e `TeleOp_BLUE`, autônomos Ivy em `Autonomo/pedro/Ivy/`, `Mech/ImportantMech/`. É a única com shooter, gate e hood ligados num TeleOp. |
| `Test` | Experimentação: `Mech/` plano, pasta `Testes/` com as bancadas, sem TeleOps e sem `@Autonomous`. |
| `Regional` | Saiu da `Test`: `Autonomo/` virou `Autonomous/`, tem `Ivy/RED/RED.java`, `TeleOp/Teleoperado` e `TeleoperadoLed`, sem `Testes/`. Shooter, gate e hood não estão ligados em nenhum TeleOp aqui. |

Sempre rode `git branch` antes de assumir que um arquivo existe.

## O que foi feito (2026-11-20)

| # | Mudança | Arquivo | Branches |
| :-: | :--- | :--- | :--- |
| 1 | `HoldPosition`: condição `&&` virou `\|\|` e o path é criado uma vez (`!follower.following()`) | `AutoPath.java` | só `Regional` |
| 2 | `pathzika`: path com `.constant(pose)`. Sem heading o Pedro 3.0.0 lança `path has no heading` | `AutoPath.java` | só `Regional` |
| 3 | `getDistance`: ângulo em graus passava direto para `Math.sin` (radianos) | `Mech/LimeLight.java` | `Regional`, `main`, `Test` |
| 4 | `getSin`: tabela `SENO` com interpolação linear e fallback `Math.sin(Math.toRadians(...))` fora de 45°-70°. Antes buscava chave `double` num mapa `Integer` (sempre `null`, `NullPointerException`) | `Mech/LimeLight.java` | `Regional`, `main`, `Test` |
| 5 | Documentação: `CLAUDE.md`, `README.md` e este arquivo | raiz | `Regional`, `main`, `Test` |

Nada disso foi compilado nem testado no robô.

## Bancadas de tuning (2026-12-07, só `Regional`)

| Arquivo | Para quê |
| :--- | :--- |
| `TESTES/ShooterTuning.java` | P, F e alvo do shooter e do midTake ao vivo (gamepad1 = shooter, gamepad2 = midTake); mostra o `BasePotence` normalizado para 12,97 V |
| `TESTES/ShootingTable.java` | Levanta a `ValuesToShoot`: dpad ajusta vel/hood, RT abre o gate só com o shooter no alvo, telemetria imprime `dist(...)` pronto |
| `TESTES/ShooterPF.java` ("Shooter P F") | Tuner simples, só gamepad1: A liga, ▲▼ P ±1, ◀▶ F ±1, LB/RB alvo ±100 rpm (tela toda em rpm, inicial 3600), RT feeder (só em ESTAVEL), Y volta bola; telemetria Estado/Alvo/Vel/Erro/Queda/P/F e linha para copiar |
| `TESTES/TuningShooterMidTake.java` ("Tuning Shooter 67") | Tudo pelas setinhas: gp1 ▲▼ P, ◀▶ F; gp2 ▲▼ D, ◀▶ alvo; mesmos P/D/F no shooter e no midTake; mostra oscilação, queda e linhas COPIAR |
| `Mech/Turret/TurretTunning.java` | Motor renomeado para `"turret"` (igual ao `FinalTeleOp`); LT mede vel. máxima e sugere kV, START aplica |

Compilado, não testado no robô. Zero do encoder do hood = posição quando o hub liga (nunca é resetado).

## Turret automática na RedTele (2026-12-08, só `Regional`)
- `RedTele`: tracking da turret (odometria + Limelight) no **gamepad2 A**; desligado = gatilhos do gamepad2. Correção de pose (gamepad1 X) chama `tracker.onPoseCorrected()`.
- Pose inicial vem do autônomo: autos gravam `StoragePosition.LastPose/alliance/turretDeg` no `stop()`; a TeleOp lê no `runOpMode` (não em `static final`) e limpa ao terminar. Sem autônomo: `RED_DOWN` e turret em -180°.
- `TurretController.setAngle(deg)`: define o ângulo atual por offset (o encoder zera no construtor; atribuir `angleDeg` direto não adianta).
- Correções 2026-12-08: `gearRatio = 44.0 / 12.0` (antes `44/12` = 3 por divisão inteira → turret girava ~82% do pedido e mirava perto da hive azul); filtro de velocidade `0.7/0.3` (antes `0.1/0.3` lia 1/3 da vel. real e inflou o kV). **kV/kP/kS atuais foram medidos com a escala errada: refazer na `TurretTunning`.**
- Não testado no robô.
- Correções 2026-12-09: `txSign = -1` (o +1 de 08/12 não foi validado — `TurretTunning` não usa Limelight — e fazia o bias realimentar: turret passava do alvo ao ligar o tracking; confirmado RT = esquerda = ângulo sobe). `RedTele` mostra `tx` cru da Limelight. `LimeLight.heightLimelight` 25 → 34,09 cm (robô novo; distâncias ~11% menores, rever `ValuesToShoot`). `PoseCorrection.camFwdIn` = 8,3 cm (CAD), `camLeftIn` = 0.
- `ValuesToShoot` (2026-12-09): chave = distância **horizontal do eixo da turret até a hive pela odometria** (`hive.distanceFromTurretToHive`), não mais Limelight. Pontos entram como `ponto(x, y, headingDeg, hood, vel)` (calcula a distância com a mesma conta da partida). Único ponto: `RED_DOWN` (62, 8, 90°) → **1695** (tuning 10/12), hood NaN. Fora dos pontos: compensador leve `vel × (d/dMedida)^0,5`, limitado a ±10% (`DIST_EXP`, `MAX_COMP`). `RedTele`, `FinalTeleOp` e os 4 autos Ivy consultam pela odometria; `RedTele`: midTake = shooter + 50. `ShootingTable` ainda mede distância pela LL (só informativo).
- `ValuesToShoot` (2026-12-11): **uma tabela por aliança** (`ValoresRED` / `ValoresBLUE`). Pontos: `ponto(Alliance, x, y, headingDeg, hood, vel)` (distância calculada até a hive daquela aliança). Consulta: `motorPower(dist, alliance)` / `servoPosition(dist, alliance)`; todos os chamadores passam `hive.getAlliance()`.
- Autos Ivy (2026-12-11): `RED`/`BLUE` = atira 5 s → garden → corner → `verificaHive()` (mesmo `hiveCaiu()` do `INTERMEDIARE_RED`: TY mudou > 5 ou tag perdida > 300 ms, até 1,5 s) → caiu: estaciona; não caiu: `atirar(3000)` e estaciona. `REDFlower`/`BLUEFlower` = F flower → abaixa o braço → G flower → `race(espera tag + atirar(6000), 7,5 s)` → desliga tiro, sobe o braço → PARK (sem tiro inicial).
- Shooter/midTake (2026-12-12, `Regional`): **midTake saiu da corrente do shooter**. Shooter sozinho no PIDF de velocidade do hub (**tuning 12/12: kP 1, kD 0,5, kF 13**, alvo 1095 ticks/s = 2346 rpm, bateria 12,56 V fator 1,054; valores na ref. 13,24 V). `midTake.run(on)` = `setPower` bruto `MidTake.POWER` 1,0 (sem fator de bateria), `RUN_WITHOUT_ENCODER`, sem PID; `followShooter`/`FOLLOW_*` removidos (Tele, 9 autos e testes trocados). `isReady` virou máquina de estados `Shooter.updateFeedState(on, alvo)` → `DESLIGADO / ACELERANDO / ESTAVEL`: ESTAVEL quando |erro| ≤ `STABLE_TOL` 100 ticks/s por `STABLE_MS` 250 ms; volta a ACELERANDO se cair mais que `DROP_TOL` 300 rpm (140 ticks/s). No `Tele`, com RT ligado o feeder só empurra (RB) em ESTAVEL; voltar bola sempre liberado. Autos **não** usam (testado 12/12: travava o feeder no tiro por tempo; revertido).
- Autos (2026-12-10): garden `waitMs(2000)` nos 6 autos com garden. Verificação de queda da hive (SOLO/INTERMEDIATE): `hiveCaiu()` = TY mudou > 5 com tag vista, ou tag perdida > 300 ms; sai cedo, máx 1,5 s (antes 2,5 s fixos). Turret `kP` 0.0179 → 0.025 (estava lenta; não testado).
- Feedback autos vermelhos (2026-12-10): `AutoRED`: tentativa sem a "lambidinha" e feeder 0,8 não funcionou; voltou igual ao 2 cycle (lambidinha 100 ms, feeder 1). `2 cycle AutoRED`: `SeeingTag` 3→1 s e 1,5→0,8 s, garden 3 s. `SOLO AutoRED`: flower aberta no garden, garden 3 s. `hiveCaiu()` (4 autos): `TYinit` = primeira leitura com tag (antes lia na chegada e sem tag dava 0 → falso "caiu"); SOLO/2 cycle vermelhos mostram TYinit/TY/tag na telemetria.
- Tuning shooter 10/12 (RED_DOWN, 1695 ticks/s ≈ 3630 RPM, bateria 11,48 V carregada / 12,42 V parada): `Shooter` kP 88, kD 6, kF 10 (referência 13,24 V; o `BatteryComp` multiplica pelo fator, 1,153 no teste); `MidTake.FOLLOW_F` 10. O encoder do shooter/midTake lê velocidade **negativa** (o controle funciona; a telemetria mostra o sinal).
- Gate (2026-12-12): nos 9 autos Ivy o shooter liga e, só depois de 2,5 s fixos (`gateOpen()` = `Shooting && timer > 2.5`), abrem o gate e entram feeder e midTake (`midTake.run(gateOpen())`, feeder do tiro preso ao `gateOpen()`; na coleta o feeder segue livre). Sem espera extra antes do feeder. No `Tele` o gate continua: abre no alvo (`Shooter.atSpeed(alvo, 60)`) ou em 3 s.
- Mira extra no lado da outra aliança (2026-12-09): `HiveTracking.extraAimDeg` soma `TurretConfig.oppositeSideExtraDeg` (4,5°) no sentido em que a mira já desvia da frente da hive, quando vermelho x > 72 / azul x < 72 (histerese 2 in). Somado só no alvo da `TurretTracking` (não entra no bias).
- Autos Ivy (2026-12-09, os 4: `RED_solo`, `REDFlower`, `BLUE`, `BLUEFlower`): turret começa em -180° (`setAngle`); rotina única = atira 3 s → vai ao GARDEN (`GIRA_CEDO`, 8 s) com feeder em RB (`Intake`) → para o feeder → estaciona (`RED_PARKAUTO` / `BLUE_PARK`, `FIXO`, 8 s). Rampa sempre fechada (as duas). Rotinas de flower antigas removidas (estão no git; `MainPath()` do `RED_solo` ficou sem uso).
- TeleOp única "Tele" (classe `RedTele`, 2026-12-09) para as duas alianças: aliança/pose/turret do autônomo (`StoragePosition`); sem autônomo, no init gamepad1 X = azul, B = vermelho e pose padrão `RED_DOWN`/`BLUE_DOWN`. Dpad esquerdo = park da aliança. Field centric: frente fixa em 90° (`FieldCentric.setForward`), não o heading em que o auto terminou. Init+Stop não apaga o `StoragePosition`; ao fim de partida real apaga pose/aliança e guarda o ângulo da turret. `BlueTele`, `FinalTeleOp` e `RedTeleTurret` estão `@Disabled`.
- Pendente: `HiveTracking.TURRET_OFFSET_X_IN` (24,8 cm) não bate com o CAD (eixo ~6 cm atrás do centro geométrico); medir eixo → ponto de tracking do Pinpoint. `.fmap`: tags 30–33 em y=78,9 in vs `TAG_POS` 83,7 in.

## Replay de partida (2026-12-18, branch local `replay-logger`, base `Regional`)
- `Mech/MatchLogger.java`: grava CSV em `/sdcard/FIRST/logs/match_AAAAMMDD_HHMMSS_<tag>.csv`. API: `open(tag)`, `put(chave, valor)`, `commit()` (1 linha por loop), `close()`. Colunas = chaves do primeiro `commit()` + `loop_ms` (tempo entre dois `commit()`, automático). Nunca lança exceção: se o arquivo falhar, desliga.
- `Mech/LogRow.java`: colunas comuns (pose Pinpoint `odo_*` e corrigida `pose_*`, visão, turret, shooter em ticks/s, hood, distância, bateria, rt_on, gate, aliança). TeleOp e autônomos chamam `LogRow.put(...)` antes de `log.commit()`, então o formato é igual.
- `TeleOp/Tele.java`: abre o log antes do loop, chama `LogRow.put` + colunas extras (`hold`, `fieldcentric`, `bolas`) no fim de cada loop e fecha ao sair. Arquivo `..._tele.csv`.
- Autônomos Ivy ativos (`RED`, `REDFlower`, `SOLO_RED`, `INTERMEDIARE_RED`, `BLUE`, `BLUEFlower`, `SOLO_BLUE`, `INTERMEDIATE_BLUE`): `log.open("auto_" + nome da classe)` no `start()`, `LogRow.put` + `log.commit()` no fim do `updateMech()`, `log.close()` no `stop()`. `INTERMEDIARE_REDoficial` (`@Disabled`) ficou sem log. Autônomo novo: copiar esses 3 pontos.
- `replay/replay.html`: página sem dependências. Abre o CSV (arrastar ou botão) e mostra campo 144x144, rastros, correções da Limelight, gráficos do shooter/turret/bateria e linha do tempo. `replay/exemplo.csv` é dado sintético para testar a página.
- Como usar: puxar o CSV do Control Hub (Device Explorer do Android Studio ou `adb pull /sdcard/FIRST/logs/`) e abrir no `replay.html`.
- Não compilado no Android Studio e não testado no robô. Sentido da turret no campo (heading + ângulo) é suposição: tem checkbox para inverter.

## Pendências e riscos
- `AutoPath` ainda tem o `HoldPosition` antigo e o path sem heading em `main` (`Autonomo/pedro/AutoPath.java`) e `Test`. Só a `Regional` foi corrigida.
- A distância mudou com a correção de radianos. Pontos da `ValuesToShoot` medidos antes podem precisar de nova calibração. A maioria das entradas ainda é `NaN` (não medida).
- Na `main` o gate abre por **timer fixo de 1,5 s**; na `Regional` abre pela velocidade medida (ver Gate 2026-12-10). Posições aberto/fechado ainda não testadas.
- `HoodServo.MaxServoTICKS` ainda não foi medido. Posições do hood ainda não foram testadas.
- Retângulo proibido (`X_MIN..Y_MAX`, agora em `AutoRoute.java`) é um chute, marcado `shortcut:` / `MEDIR`.
- `Regional`: `AutoPath` foi dividido. `AutoRoute` (rota Dijkstra, sem Follower), `AutoPathTeleOp` (botões + `HoldPosition`) e `AutoPathAuto.goTo(StartPose, timeoutSeg)` (Command Ivy para autônomo; 3º parâmetro `AutoPathAuto.Heading` = `FIXO`/`GIRA_NO_TRAJETO`/`GIRA_CEDO`; TeleOp continua com heading travado). Guia: `~/Documentos/guia_autopath.txt`.
- `Regional`: quinas do `AutoRoute` viraram Bézier cúbica (`curva()`), tangente às retas e com o meio passando 4 in por dentro do corner (`CORTE = 4`, raio mín. ~5.4–7 in). Começa/termina `R_CURVA = 24` in antes/depois. Curva que tocaria o retângulo proibido volta a ser quina. Com `CORTE = 0` o raio mínimo é ~2 in (aperta no corner); `CORTE` 3/6/9 dá raio 4.4/8.8/17.5 in. Vale para TeleOp e autônomo. Falta testar no robô.
- Tracking azul: sem field map azul e sem teste em campo.
- A tabela `SENO` dá suavidade e previsibilidade, não ganho de velocidade. `Math.sin` seria igualmente rápido.

## Como o hood funciona (versão aprovada pelo dev)
- Sistema de ajuste de angulação do tiro, em malha fechada.
- A Limelight lê o ângulo vertical da tag; somado à inclinação da câmera, a trigonometria dá a distância até a hive.
- A distância reajusta o ângulo de saída e, com ele, a curvatura (parábola) do tiro.
- `ValuesToShoot` (montada a partir de testes) devolve o alvo do hood e a velocidade do shooter, interpolando entre pontos.
- Encoder externo lê a posição real; PID leva o servo ao alvo, com zona morta, anti-windup e potência limitada.
- Alvo `NaN`: o servo para. Os TeleOps da `main` seguram o último alvo válido.
- O hood usa **distância até a hive**, não o ângulo da mira da turret.

## Preferências do dev
- Responder em português, em modo caveman (direto), com resumo em tópicos numerados após alterações.
- Pedir permissão antes de editar código. Dar ao menos uma ideia de implementação antes.
- Git é tarefa **somente do dev**: nenhuma IA deve commitar, dar push, subir para o GitHub nem sugerir mensagem de commit.
- **Nunca chamar a turret de "torre".** Sempre "turret".
- Textos para copiar (documento, celular): bloco ```text``` sem indentação aninhada.
- Ao explicar mecanismos para documento ou juízes: tom técnico, focar em como funciona. Não listar o que falta e não citar posições ainda não testadas.
- Quando uma tarefa não indicar o arquivo, lembrar o dev.

## Textos aprovados para o documento

Coisas legais:

```text
1. AUTOPATH (NAVEGAÇÃO ASSISTIDA NO TELEOP)
- Leva o robô a 8 pontos fixos, contornando o meio da arena.
- Dijkstra escolhe a menor rota pelos 4 cantos.
- Liang-Barsky evita a zona proibida do centro.
- O path é contínuo e o heading fica travado. O stick é o override.
- HoldPosition segura a pose e, se o robô for empurrado em qualquer eixo, volta por um path com heading definido.

2. CONTAGEM DE BOLAS + FEEDBACK NO LED
- O sensor detecta por cor (HSV) ou distância.
- Conta pela borda de subida (0 a 4), com modo inverso e reset manual.
- O LED muda de cor conforme a carga: apagado, vermelho, laranja, amarelo e verde.

3. SHOOTER + GATE
- PIDF de velocidade com F compensado pela tensão da bateria, filtrada.
- O gate abre 1,5 s depois de ligar, para a bola não sair com o shooter lento.

4. HOOD (AJUSTE DE ANGULAÇÃO)
- Ver seção "Como o hood funciona".

5. TURRET AUTOMÁTICA
- Estimador que mistura odometria e visão.
- Compensação de latência da Limelight, feedforward e correção de pose por MegaTag.

6. DIREÇÃO FIELDCENTRIC
- Roda pelo Pedro Follower, então odometria e controle compartilham o mesmo drivetrain.
```

Aprendizados e habilidades:

```text
- Reaproveitamento de código do autônomo (Pedro Pathing) no TeleOp, unificando odometria e controle manual.
- Aplicação de matemática em classes: grafos (Dijkstra), geometria (Liang-Barsky), trigonometria e interpolação linear.
- Integração entre mecanismos: sensor de cor com LED, distância com hood e shooter, shooter com gate, turret com odometria e visão.
- Teoria de controle: PID, PIDF, feedforward, anti-windup e zona morta.
- Compensação de bateria no shooter, com tensão filtrada.
- Fusão de sensores: odometria e visão, com compensação de latência.
- Otimização do loop de controle: reenvio de parâmetros só quando mudam e bulk caching.
```

## Não verificado
- A turret (`Mech/Turret/`) e o `PollenDetector` foram descritos pelo `CLAUDE.md`, não lidos linha a linha.
- Os autônomos Ivy da `main` não foram lidos.
- Nenhuma branch foi compilada após as mudanças acima.
- `Regional` (2026-12-07): erro "t must be between 0 and 1" no autônomo era o `Path.linear(a, b, 0.3)` do Pedro 3.0.0 (modo `GIRA_CEDO` do `AutoPathAuto`), que estoura depois de 30% da rota. O `linear` do Pedro também gira ao contrário (`pathCompletion = 1 - t`). `AutoPathAuto` agora usa `gira(a, b, fimT)` próprio nos dois modos (`GIRA_NO_TRAJETO`, `GIRA_CEDO`). Não usar `.linear(...)` do Pedro 3.0.0.
