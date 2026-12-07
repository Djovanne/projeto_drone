# PSI3442, segunda prova: relatório do grupo 08

Hugo dos Reis (NUSP 12544308), Matheus Rafael de Souza (NUSP 13684658) e Giovanni Antonio Silva de Oliveira
(NUSP 14575064).
Usamos IA como apoio na escrita deste relatório e do código e entendemos cada trecho deles (seção 12).

> Versão de trabalho de 07/12/2026. Os itens marcados com ⚠ dependem do voo real ou de informação que ainda falta, e
> saem antes da entrega.

## 1. Problema e abordagem

São dois projetos com a mesma arquitetura de comando, supervisão e registro: o quadrado de familiarização (P01 a P06)
e a busca dos balões (R01 a R09), os dois com o DJI Mini 4 Pro dentro da sala. A abordagem é autonomia em duas
camadas. A aplicação de missão, em Python no notebook, percebe, estima, planeja e supervisiona, e o controlador de voo
da DJI executa e estabiliza. As duas camadas se falam por um app Android com o Mobile SDK v5, preso ao controle remoto.

O trabalho seguiu o modelo espiral [5], com o risco decidindo cada volta. A primeira volta, entregue em 27/11, fixou
requisitos, alternativas, riscos e a arquitetura em SysML. A segunda implementou e verificou sem a aeronave: a estação
com os dois projetos, o app de ponte, a simulação do Projeto 1 e um app falso para testar a comunicação. A terceira, em
07/12, integra com o drone do laboratório e mede o que só o drone informa, e a quarta são as missões em voo real ⚠.

## 2. Hipóteses

- **Sala:** piso com textura e luz para o posicionamento por visão, que pede padrão visível, refletividade difusa
  acima de 20% e mais de 15 lux [1]. Sem GNSS.
- **Posição horizontal:** velocidade da DJI integrada pelo app desde a decolagem, sem posição absoluta. A deriva
  cresce com o tempo, e por isso a posição de verdade é medida por fora (seção 7).
- **Altura (P01):** medida do piso até a face inferior do corpo da aeronave, onde ficam os sensores de baixo.
- **Balões:** parados, presos por fio curto a um peso, com diâmetro de 0,25 m ⚠ (medir os da aula). Cores-alvo
  vermelho e azul, não alvo verde e amarelo, tudo no arquivo de configuração (R01).
- **Envelope do drone (R04):** 298 × 373 × 101 mm com as hélices abertas [1].
- **Operador:** só inicia e interrompe a missão. Um piloto de segurança fica com o controle e assume pela pausa.
- **Referencial local:** origem no ponto de decolagem, x e y no plano do piso, z para cima, A acima do ponto inicial.

## 3. Arquitetura

### 3.1 Níveis 0 e 1

O modelo está em `modelo/grupo08-p2-arquitetura.sysml` (SysML 2.0, feito no Eclipse SysON v2026.9.0 [4]), com o
projeto do SysON exportado em `modelo/grupo08-p2-syson.zip` e as vistas em PNG. Ele traz os 16 requisitos (P01 a P06,
R01 a R09 e o T01 das tolerâncias), o nível 0 de contexto, o nível 1 com as funções alocadas e os estados da missão.
O sistema de interesse é a estação do operador, a aplicação de missão e o drone, e ficam fora o operador, o ambiente
físico e o simulador. A borda do nível 1 tem exatamente os sete fluxos que cruzam a fronteira no nível 0, como mostram
as figuras 1 e 2 a seguir. ⚠ Falta levar ao modelo o nível n da seção 3.2 e o app de ponte.

![Figura 1. Nível 0: o sistema de interesse (estação, aplicação e drone) e o que está fora dele](modelo/grupo08-nivel0-contexto.png)

![Figura 2. Nível 1: funções e elementos, com os fluxos entre eles e a mesma borda do nível 0](modelo/grupo08-nivel1-sistema.png)

### 3.2 Nível n

Cada função do nível 1 virou um módulo da estação (`drone_system/`). A pasta `simulacao_p1/` repete as funções do
Projeto 1 numa versão mais simples, que é a referência da simulação e a reserva para o voo do quadrado.

| Função | Estação (`drone_system/`) | `simulacao_p1/` | Algoritmo e dados | Taxa | Erro tratado |
|---|---|---|---|---|---|
| configurar a missão | `core/config_loader`, `config/*.yaml` | `load_config`, `config*.json` | arquivo com unidades do SI e cores em HSV | na partida | valor fora do enunciado impede a missão |
| perceber e classificar | `perception/balloon_detector` | (só no P2) | máscara HSV por cor, abertura e fechamento, contorno, círculo mínimo e confirmação em 3 quadros seguidos | a cada quadro, até 10 Hz | sem detecção, a missão segue na busca |
| estimar estado e distância | `perception/distance_estimator` | `DjiDrone` | Z = f·D/(2r) com incerteza e média móvel de 5 (seção 6), posição pela velocidade integrada | 10 Hz | estimativa inválida leva à espera e recuperação |
| planejar a missão | `states/`, `core/mission_manager`, `missions/` | `run_mission` | máquina de estados da seção 3.3 | 10 Hz | falha crítica em qualquer estado leva ao término seguro |
| controlar | `control/` | `run_mission` | proporcional em posição, com saturação de velocidade e de aceleração | 10 Hz | sem estado válido, comando zero e o drone paira |
| supervisionar | `safety/safety_supervisor` | `DjiDrone.problem` | volume seguro, bateria, tempo de missão, idade da telemetria e limites de velocidade | 10 Hz | falha crítica leva ao pouso no lugar |
| registrar e mostrar | `interface/main_window` (PySide6), `logging_system/` (CSV e JSONL) | CSV e resumo JSON | uma linha por ciclo e um evento por linha | 10 Hz | o log não trava a malha |
| comunicar com a aeronave | `communication/`, `drone/android_bridge` e o app (`android_app/`) | `ponte_djibridge.py`, com o mesmo app | TCP com cabeçalho binário e JSON (seção 4) | telemetria a 20 Hz | watchdog de 0,5 s nas duas pontas |
| executar o voo | controlador da DJI | o mesmo | virtual stick em velocidade no referencial do chão, decolagem e pouso automáticos | interna | failsafe da DJI |

Os parâmetros em comum têm o mesmo valor nas duas implementações: malha de 10 Hz, as tolerâncias do T01 e pouso com a
bateria em 20%. A estação limita a velocidade a 0,45 m/s na horizontal e 0,30 m/s na vertical, e a 0,15 m/s na
aproximação final ao balão.

### 3.3 Estados

A máquina de estados é a do modelo, a mesma nos dois projetos, e só muda o que se busca: um vértice fixo no Projeto 1
e um balão a encontrar no Projeto 2 (figura 3, a seguir). Na estação ela está em `drone_system/states/`, com um
estado do código para cada estado do modelo.

| Estado no modelo | Estação | `simulacao_p1/` |
|---|---|---|
| Inicialização / Espera | INIT | antes da decolagem |
| Decolagem | TAKEOFF | TAKEOFF |
| Busca / Deslocamento | SEARCH_OR_MOVE | MOVE |
| Aproximação | APPROACH | MOVE, até entrar na tolerância |
| Permanência (60 s) | HOLD | HOLD |
| Afastamento | RETREAT | MOVE para o próximo vértice |
| Espera / Recuperação | WAIT_RECOVERY | não tem (o P1 não perde alvo) |
| Retorno | RETURN | RETURN |
| Pouso suave | SOFT_LANDING | LAND |
| Falha / Término seguro | EMERGENCY_ABORT | FAILSAFE (pouso no lugar) e ABORTED (o piloto assume) |
| Fim | COMPLETED | DONE |

![Figura 3. Estados da missão, os mesmos para os dois projetos](modelo/grupo08-estados-da-missao.png)

## 4. Integração com a DJI

O caminho é notebook, Wi-Fi com TCP, app Android, USB, controle RC-N2 ou RC-N3, enlace O4 da DJI e aeronave. A DJI
informa cerca de 120 ms de latência entre a aeronave e o controle [1]. O Mobile SDK para Android lista o Mini 4 Pro
só com o RC-N2 e o RC-N3 [2, 3], e a aplicação de missão nunca roda no controlador de voo.

| Item | Versão |
|---|---|
| drone e controle | DJI Mini 4 Pro, ⚠ firmware e modelo do controle anotados em 07/12 |
| Mobile SDK | 5.21.0 (`android_app/gradle/libs.versions.toml`) |
| app | Kotlin, minSdk 24 e targetSdk 33 |
| celular dos testes | Samsung Galaxy Note 9 (SM-N9600), Android 10 |
| estação | Python 3.13, com as bibliotecas de `drone_system/requirements.txt` (PyYAML, numpy, OpenCV, PySide6 e pytest) |
| `simulacao_p1/` | Python 3.12, só a biblioteca padrão, e matplotlib para os gráficos |

O app (`android_app/`) é cliente TCP: o celular conecta na porta 5000 do notebook, manda a telemetria a cada 50 ms e
quadros da câmera de 640 × 360, no máximo um a cada 100 ms. O protocolo está em
`drone_system/docs/ANDROID_BRIDGE_PROTOCOL.md`: cabeçalho de 9 bytes com tipo, tamanho e sequência, e conteúdo em
JSON ou JPEG. O Hugo fez em paralelo outro app de ponte, o ponte-dji-g08, que ficou como reserva no repositório
ReisHugo123/psi3442-p2-grupo08, e a `simulacao_p1/` sabe falar com os dois.

Correspondência entre a interface do app e as APIs oficiais do Mobile SDK v5, conferida em
`android_app/app/src/main/java/br/usp/poli/psi3442/djibridge/dji/DjiDroneController.kt`:

| Interface do app | API oficial | Observação |
|---|---|---|
| registro | `SDKManager.init` e `registerApp` | App Key no `AndroidManifest.xml` |
| comando `velocity` | `VirtualStickManager`: `enableVirtualStick`, `setVirtualStickAdvancedModeEnabled` e `sendVirtualStickAdvancedParam`, com `VirtualStickFlightControlParam` em velocidade, referencial `GROUND` e guinada em velocidade angular | `vx` vai no roll (norte), `vy` no pitch (leste), `vz` no throttle e `yaw_rate` em graus/s |
| comando `takeoff` | `FlightControllerKey.KeyStartTakeoff` por `KeyManager.performAction` | |
| comando `land` | `FlightControllerKey.KeyStartAutoLanding` | não trata a confirmação de pouso que a DJI pode pedir perto do chão ⚠ |
| comando `emergency_hover` | virtual stick zerado e `FlightControllerKey.KeyStopGoHome` | trava os comandos de velocidade até o próximo `takeoff` |
| comando `return_to_home` | nenhuma: zera o virtual stick e a estação comanda a volta por `velocity` | em sala não há GNSS para voltar |
| telemetria | `KeyManager.listen` em `KeyAltitude`, `KeyUltrasonicHeight`, `KeyAircraftVelocity`, `KeyAircraftAttitude`, `KeyIsFlying`, `KeyAreMotorsOn`, `KeyFlightMode`, `KeyConnection` e `BatteryKey.KeyChargeRemainingInPercent` | x e y saem da velocidade integrada desde a decolagem |
| quadros da câmera | `MediaDataCenter`, `cameraStreamManager.addFrameListener` | convertidos para JPEG de 640 × 360 |
| pausa do piloto | `setVirtualStickStateListener` | o app marca o virtual stick como desligado, e o próximo `velocity` religa (seção 4.1) |

**APIs exercitadas com o drone:** ⚠ nenhuma até 07/12. **Testes sem aeronave:** a estação com o app no celular e sem
o drone (06/12), a `simulacao_p1/` contra o app falso (07/12) e os 51 testes automáticos da estação em
`drone_system/tests/`, todos aprovados, na seção 7.2. **Mocks:** o simulador da estação
(`drone/simulator`), o cliente Android falso dela (`communication/mock_android_client.py`), o `SimulatedDrone` e o
app falso da `simulacao_p1/`. **Ainda não validado:** tudo que passa pela aeronave, a começar pelos eixos do virtual
stick (a convenção roll para norte e pitch para leste vem da referência da DJI, e `teste_ponte.py eixos` confere em
voo), a altura sem GNSS, a decolagem e o pouso pelo SDK e o vídeo.

### 4.1 Latência e perda de comunicação

Entre a missão decidir e o drone responder somam-se o ciclo de 0,1 s da malha, o Wi-Fi até o celular ⚠ (o
`teste_ponte.py ler` mede o maior intervalo entre duas mensagens) e os cerca de 120 ms do enlace [1]. A simulação do
P1 já atrasa cada comando e cumpre o T01 (seção 7.1), e a 0,45 m/s de cruzeiro 0,2 s de atraso são 9 cm de percurso,
bem dentro dos 0,30 m de tolerância. O efeito pesa no Projeto 2: a 0,15 m/s, a velocidade final de aproximação da
estação, cada 0,1 s de atraso são 1,5 cm, quase um terço da faixa de 5 cm. A velocidade perto do balão tem que cair
abaixo disso ⚠ (fechar o valor com o atraso medido em 07/12).

A perda de comunicação é tratada nas duas pontas:

| Onde | O que acontece |
|---|---|
| app | 0,5 s sem nenhum pacote do notebook: zera o comando e o drone paira com o virtual stick ligado |
| estação | heartbeat a cada 0,15 s. Telemetria com mais de 0,5 s, medida pela hora de chegada no notebook: EMERGENCY_ABORT e pouso no lugar. Conexão perdida: SAFETY_COMM_LOST |
| `simulacao_p1/` | telemetria parada por mais de 1 s: FAILSAFE com pouso no lugar. Missão parada por 3 s ou Ctrl+C: o notebook manda `emergency_hover` e o drone paira. Conexão perdida: a missão encerra e o watchdog do app faz o drone pairar. Nos dois casos o piloto assume |
| enlace do controle | failsafe da DJI, configurado para pairar ou pousar e nunca voltar por GNSS ⚠ (conferir no drone) |

Há um cuidado a mais. O app religa o virtual stick a cada comando de velocidade e não manda o estado dele na
telemetria, então a pausa do controle só devolve o drone ao piloto quando o notebook para de comandar. O procedimento
é parar a missão no notebook (o botão de emergência da estação, que manda `emergency_hover`, ou Ctrl+C na
`simulacao_p1/`) e depois apertar a pausa ⚠ (corrigir no app, travando os comandos quando a DJI retirar o virtual
stick).

## 5. Critérios de aceitação do Projeto 1 (T01)

Submetidos aos docentes na entrega de 27/11 ⚠ (registrar a aprovação). São os mesmos valores em
`drone_system/config/project1_square.yaml` e na classe `Config` de `simulacao_p1/drone_sim.py`.

| Grandeza | Critério | Base |
|---|---|---|
| altura de voo | 1,80 m ± 0,10 m | precisão vertical de pairado com posicionamento visual, ±0,1 m [1] |
| posição no vértice | ± 0,30 m no plano | precisão horizontal de pairado de ±0,1 m [1], com folga para a deriva da posição sem GNSS |
| voo pairado | velocidade horizontal até 0,2 m/s e vertical até 0,1 m/s | abaixo disso o drone conta como parado |
| pouso suave | velocidade vertical no toque até 0,5 m/s | ⚠ conferir no primeiro voo |

Se a altura, a posição ou a velocidade sair do critério durante um vértice, a contagem dos 60 s reinicia.

## 6. Medição da distância aos balões (R04 e R05)

A estação estima a distância pelo tamanho aparente do balão (`perception/distance_estimator`). Com o raio r em pixels
do círculo mínimo, o diâmetro real D e a distância focal f, a distância da câmera ao centro do balão é Z = f·D/(2r)
pelo modelo de câmera pinhole [7], e a distância ao envelope desconta o raio do balão e a distância da câmera até a
frente das hélices, d = Z − D/2 − 0,15 m. A incerteza vem do raio e do diâmetro, σZ/Z = √((σD/D)² + (σr/r)²). Com os
valores da configuração (D = 0,25 ± 0,01 m, σr = 2 px e f = 520 px para 640 × 360, todos ⚠ a calibrar), a 0,5 m da
câmera o balão tem r = 130 px e σZ fica perto de 2 cm, dominado pelo diâmetro.

O limite do método aparece antes da faixa de 5 cm. O balão ocupa a altura inteira do quadro (2r = 360 px) com
Z = 0,36 m, ou seja, com d perto de 9 cm. Abaixo disso o círculo é cortado pela borda e o tamanho aparente deixa de
valer, e a estação passa a um critério de perto, pela fração da imagem ocupada pelo balão ⚠ (calibrar). Antes disso o
balão já sai de foco, porque a câmera foca de 1 m ao infinito [1], e a borda borrada aumenta o erro no raio ⚠ (medir
σr com o balão a 0,5 m). Esse é o maior risco técnico do Projeto 2.

A validação fica fora do algoritmo, como pede o R05. Uma câmera lateral fixa, perpendicular à aproximação e com uma
régua no plano do movimento, grava a 30 quadros por segundo, mais rápido que a malha de 10 Hz. A distância entre a
superfície do balão e a ponta da hélice é medida quadro a quadro, com a incerteza da escala em pixels, e nunca entra
na estação.

## 7. Resultados

### 7.1 Simulação do Projeto 1

Só software, em `simulacao_p1/drone_sim.py`, com o relógio do simulador em passo de 0,1 s, mais rápido que o tempo
real. O drone é um ponto material, a velocidade pedida chega um ciclo depois e muda com aceleração limitada. Os
resultados ficam em `simulacao_p1/results/`, separados dos de voo.

| Cenário | Final | Missão | Erro de altura | Erro de trajetória | Fechamento | Reinícios | Toque |
|---|---|---|---|---|---|---|---|
| nominal (`config.json`) | completa | 268,5 s | 0,064 m | 0,000 m | 0,000 m | 0 | 0,025 m/s |
| empurrão de 0,4 m aos 100 s (`config_disturbance.json`) | completa | 299,5 s | 0,064 m | 0,000 m | 0,000 m | 1, em B, que fecha em 91,0 s | 0,025 m/s |
| empurrão de 0,8 m aos 100 s (`config_failsafe.json`) | FAILSAFE e pouso no lugar | 107,7 s | 0,064 m | não se aplica | 2,3 m de A | não se aplica | 0,025 m/s |
| ruído de 2 cm e 2 cm/s, semente 1 (`config_noise.json`) | completa | 267,7 s | 0,083 m | 0,013 m | 0,011 m | 0 | 0,042 m/s |

Com mais ruído na leitura (sementes 1, 2 e 3), 2 cm ainda fecha os quatro vértices, 2,5 cm faz um vértice levar 623 s
e 3 cm não fecha nenhum em 20 min. Quem derruba a contagem é o limite de 0,1 m/s de velocidade vertical do pairado, e
não a faixa de altura, então o ruído da velocidade vertical medido no drone decide se o T01 fecha sem filtro ⚠.

### 7.2 Testes sem aeronave

**Estação, 06/12.** Seis sessões com o app no celular e sem o drone, em `evidencias/2026-12-06-estacao-sem-drone/`.
Nenhuma voou, e a supervisão respondeu a cada falha: conexão fechada pelo app (SAFETY_COMM_LOST), meio segundo sem
telemetria (COMM_LOST), telemetria com 0,87 e 0,92 s de idade (EMERGENCY_ABORT com pouso no lugar), bateria lida como
0% sem o drone (abortado na decolagem) e o botão de emergência do operador. Duas dessas falhas eram do ambiente de
teste e foram corrigidas no mesmo dia. A falta de telemetria vinha da economia de energia do Wi-Fi do celular, e o app
passou a segurar o Wi-Fi e a mandar a telemetria a 20 Hz. A idade alta vinha do relógio do celular, 0,73 s atrás do
notebook, e a estação passou a medir a idade pela hora de chegada (os dois `LOG_IA.md`). ⚠ Repetir com a versão
corrigida.

**Testes automáticos da estação, 07/12.** Os 51 testes de `drone_system/tests/` passaram, em 22,7 s, segundo a
rodada do Giovanni. São 12 arquivos: protocolo binário, ponte TCP com o Android (inclusive o relógio do celular
atrasado), leitura das configurações, controladores, simulador, interface gráfica sem tela, integração dos dois
projetos, percepção e distância, supervisor de segurança, máquina de estados e registro da telemetria.

**`simulacao_p1/` contra o app falso, 07/12.** O app falso imita o protocolo do app e voa o ponto material da
simulação em tempo real, virado 30 graus do norte. Ele exercita o protocolo, a conversão de referenciais e as
respostas a falha, mas não o drone, e os logs dessas rodadas saem marcados como `fake app, no aircraft`.

| Teste | Resultado |
|---|---|
| `ler` | 19,7 mensagens por segundo, maior intervalo de 0,078 s |
| `foto` | quadro de 640 × 360 |
| `eixos`, com os eixos certos e com eles trocados | EIXOS OK e EIXOS ERRADOS |
| `pairar` por 8 s | 100% do tempo dentro do T01, toque a 0,43 m/s |
| quadrado com 3 s por vértice | completo, erro de altura de 0,067 m, toque a 0,40 m/s |
| conexão cai no meio do quadrado | missão encerrada aos 8,8 s, com a mensagem para o piloto |
| missão para de comandar no ar | velocidade zero em 0,5 s (o drone andou 0,15 m) e emergência no app aos 3 s |
| Ctrl+C no ar | emergência no app e o drone paira |
| pedido de 5 m/s na horizontal e 2 m/s para cima | 0,50 m/s e 0,30 m/s |

### 7.3 Voo real do Projeto 1 ⚠

| Grandeza | Critério | Medido | Atende |
|---|---|---|---|
| altura nos vértices | 1,80 m ± 0,10 m | ⚠ | ⚠ |
| posição nos vértices | ± 0,30 m | ⚠ | ⚠ |
| permanência | 60 s contínuos em A, B, C e D, com os reinícios | ⚠ | ⚠ |
| erro de trajetória e de fechamento | registrados | ⚠ | |
| velocidade no toque | até 0,5 m/s | ⚠ | ⚠ |

Como a posição da missão vem da velocidade integrada, a trajetória também é medida por fora, com marcas no chão e vídeo
com trena.

### 7.4 Projeto 2 ⚠

| Cenário | Ambiente | Resultado |
|---|---|---|
| um balão-alvo | voo real | ⚠ |
| vários alvos e cores não alvo | ⚠ | ⚠ |
| sem alvos | ⚠ | ⚠ |
| iluminação ruim ou oclusão | ⚠ | ⚠ |
| alvo perto de obstáculo | ⚠ | ⚠ |
| perda de detecção na aproximação ou na permanência | ⚠ | ⚠ |
| perda de comunicação ou tempo excedido | sem aeronave, 06/12 (seção 7.2) | ⚠ completar |

Por cenário: acertos e erros de classificação, alvos concluídos, eventos indevidos, colisões, tempo de missão,
distância mínima de referência com a incerteza, erro de estimação na aproximação e tempo contínuo válido por balão, com
o reinício da contagem demonstrado.

## 8. Matriz de rastreabilidade

Na estação, os caminhos são relativos a `drone_system/`.

| Requisito | Função | Elemento | Arquivo e função | Teste e evidência |
|---|---|---|---|---|
| P01 decolar a 1,80 m | decolar e subir | planejador e app | `missions/square_flight` (TAKEOFF), `DjiDrone.start_takeoff` | simulação, erro de altura até 0,064 m. ⚠ voo, log e trena |
| P02 quadrado de 1,50 m | planejar e controlar o deslocamento | planejador e controle | `config/project1_square.yaml`, `control/`, `run_mission`, `local_to_ned` | simulação, fechamento 0. ⚠ voo, marcas no chão |
| P03 60 s por vértice | contar a permanência e reiniciar | planejador e supervisor | `missions/square_flight` (`hold_duration_s`), `within_tolerance` | simulação com empurrão, B reinicia e fecha em 91 s. ⚠ voo |
| P04 retorno e pouso suave | retornar e pousar | planejador e app | SOFT_LANDING, `DjiDrone.start_landing`, `touchdown_speed` | simulação a 0,025 m/s, app falso a 0,40 m/s. ⚠ voo e vídeo |
| P05 tolerâncias declaradas | supervisionar | supervisor | T01 nas configurações | entrega de 27/11, grandezas no CSV de cada ciclo |
| P06 modelo, código e evidências | todas | todos | `modelo/`, `drone_system/`, `android_app/`, `simulacao_p1/`, `evidencias/` | este relatório. ⚠ voo |
| R01 configuração | configurar | configuração | `core/config_loader`, `config/*.yaml`, `load_config` | quatro configurações na simulação. ⚠ P2 com dois arquivos |
| R02 percepção | perceber e classificar | percepção | `perception/balloon_detector`, faixas HSV | `tests/test_perception_and_estimation.py`. ⚠ imagens de teste e voo |
| R03 autonomia | planejar | planejador | `states/`, `missions/balloon_search` | `tests/test_state_machine.py`. ⚠ voo |
| R04 60 s a 0 < d ≤ 5 cm | aproximar e permanecer | controle e supervisor | `control/`, `target_distance_max_m` | ⚠ voo e câmera lateral |
| R05 estimação | estimar a distância | estimação | `perception/distance_estimator` | ⚠ erro contra a câmera lateral |
| R06 restrições | supervisionar | supervisor | `safety/safety_supervisor` (`safe_volume`, `obstacle_margin_m`) | `tests/test_safety_supervisor.py`. ⚠ voo |
| R07 falhas | supervisionar | supervisor e app | `safety/safety_supervisor`, `DjiDrone.problem`, watchdog do app | estação sem aeronave (06/12), app falso (07/12), simulação com FAILSAFE |
| R08 observabilidade | registrar e mostrar | painel e registro | `interface/main_window`, `logging_system/` | `evidencias/2026-12-06-estacao-sem-drone/`. ⚠ imagem do painel em voo |
| R09 reprodutibilidade | todas | todos | READMEs, configurações e sementes | ⚠ execução em outro computador |

## 9. Justificativa técnico-econômica

A plataforma já vinha decidida. O Mini 4 Pro tem menos de 249 g e firmware fechado [1], e a única forma oficial de
comandá-lo de fora é o Mobile SDK num celular Android preso ao controle RC-N2 ou RC-N3 [2, 3]. A decisão de projeto
que sobrou foi onde roda a lógica de missão, e comparamos três alternativas.

A primeira é pôr tudo no app Android, com percepção, estados e controle em Kotlin. Ela tira o salto de Wi-Fi e a
latência que ele soma, mas cada mudança exige compilar e instalar no celular, a visão computacional dá mais trabalho
que em Python com OpenCV e quase nada se testa sem o drone. A segunda, que escolhemos, deixa a missão em Python no
notebook e reduz o app a um adaptador fino, que repassa comandos e telemetria e segura o drone quando o notebook some.
É a separação em camadas das arquiteturas de robôs móveis [6]: quem decide fica fora de quem estabiliza, e o
controlador da DJI continua fechando a malha rápida. A terceira seria ROS 2 com Gazebo, que tem ferramentas melhores de
simulação, mas o Mini 4 Pro não roda ROS, então ainda faltaria a mesma ponte pelo SDK, e o custo de montar esse
ambiente não cabia no prazo.

O custo de hardware da solução é zero além do que já existia: o drone e o controle são do laboratório, e o celular e
os notebooks são dos integrantes. O software é livre ou gratuito (Python, OpenCV, PySide6, Android Studio, SysON e o
próprio SDK, que só pede o cadastro do app na DJI). O recurso escasso é o tempo com o drone. Cada bateria dá até 30 min
de pairado [1], a missão do P1 leva cerca de 4,5 min na simulação e a supervisão pousa com 20% de carga, então uma
bateria cabe em quatro ou cinco tentativas, e as aulas com o drone são poucas. Por isso a arquitetura deixa o mínimo de
dúvida para o voo: a estação roda com o simulador e com um cliente Android falso, a `simulacao_p1/` roda contra um app
falso no próprio notebook, e os testes passam em minutos antes de cada aula.

O outro custo é o risco ao equipamento. Uma colisão estraga hélice, motor ou câmera e tira o drone de uso para todos
os grupos. A energia cinética cresce com o quadrado da velocidade: a 0,45 m/s, o teto da estação, o drone de 0,249 kg
tem 0,025 J, contra 32 J a 16 m/s, a velocidade máxima de fábrica [1]. Limitar a velocidade derruba a energia de um
impacto em três ordens de grandeza e custa só tempo de missão, que o P1 tem de sobra.

O preço da escolha é o salto de Wi-Fi. Ele soma atraso aos cerca de 120 ms do enlace da DJI [1] e cria um modo de falha
a mais, a perda do socket, tratada com watchdogs nas duas pontas (seção 4.1). No P1 o atraso pouco importa, e no P2 ele
limita a velocidade final de aproximação.

Por fim, o grupo acabou fazendo dois apps de ponte em paralelo. O trabalho repetido teve um uso: o voo deixou de
depender de um único app e de uma única chave da DJI, que era o primeiro risco da entrega de 27/11. O app do Giovanni
ficou como o da entrega, porque já roda com a estação, e o do Hugo ficou de reserva.

## 10. Limitações

- A posição vem de velocidade integrada e acumula erro com o tempo. Os erros dos logs de voo são medidos contra essa
  estimativa, e a posição de verdade, por fora.
- A altura sem GNSS ainda não foi lida no drone do laboratório ⚠. O sensor de baixo só tem passos de 0,1 m.
- Com a configuração atual, o tamanho aparente do balão só vale até d perto de 9 cm (seção 6).
- Os sensores de obstáculo da frente medem a partir de 0,5 m [1], e com o desvio ligado o drone tende a frear antes do
  balão ⚠ (conferir se o SDK deixa desligar o desvio só na aproximação final).
- O app não limita velocidade e religa o virtual stick a cada comando. Os limites ficam no notebook, e a parada segue
  o procedimento da seção 4.1.
- A estação aborta com telemetria de mais de 0,5 s, e um soluço do Wi-Fi da sala pode derrubar uma missão ⚠ (medir).
- O notebook recebe a conexão do celular, e o Windows só libera isso com permissão de administrador.
- A simulação da `simulacao_p1/` é de ponto material, sem vento, efeito solo ou atitude.

## 11. Como reproduzir

- **Modelo:** no SysON v2026.9.0, *Upload a Previously Exported Project* com `modelo/grupo08-p2-syson.zip`, ou *New
  objects from text* com o `.sysml`.
- **Estação:** instalação, execução no simulador e no drone e testes automáticos no `drone_system/README.md`.
- **App:** abrir `android_app/` no Android Studio e compilar. A App Key da DJI fica no `AndroidManifest.xml` e só vale
  para o pacote `br.usp.poli.psi3442.djibridge`.
- **Simulação do P1 e testes sem drone:** `simulacao_p1/README.md`. Python 3.12 e matplotlib, configurações e sementes
  nos JSON.

## 12. Uso de IA

O grupo usou IA. A lógica do projeto é do grupo: a arquitetura em duas camadas, a máquina de estados, as
tolerâncias do T01 e a divisão das funções saíram das nossas discussões e da entrega de 27/11.

- **Estação e app (Giovanni):** Google Antigravity, com o modelo Gemini 4 Neon. As intervenções estão em
  `drone_system/LOG_IA.md` e `android_app/LOG_IA.md`, com o diagnóstico de bancada e o que mudou em cada arquivo.
- **Modelo, simulação do P1 e relatório (Hugo):** assistente Claude, da Anthropic (modelo Claude Opus 5.5, pelo Claude
  Code), de outubro a 07/12/2026, na tabela a seguir.
- ⚠ Matheus: o que usou na simulação de 04/12, se usou.

| Pedido do grupo (resumido) | O que a IA produziu | O que o grupo conferiu ou corrigiu |
|---|---|---|
| passar para SysML 2.0 os requisitos, os níveis 0 e 1 e a máquina de estados que desenhamos | o modelo e os scripts que montam as vistas no SysON | importação sem avisos, portas e fluxos conferidos por script, e o Retorno tirado de dentro de "Missão ativa" para o SysON desenhar a transição (detalhes na entrega de 27/11) |
| revisar a simulação do P1 que escrevemos e completá-la com falhas | a classe `SimulatedDrone`, atraso, ruído com semente, empurrões, FAILSAFE e o resumo em JSON | a revisão contra o P02 achou o lado de 1,8 m no config, com a validação aceitando de 1,5 a 1,8 m, e fixamos 1,50 m, com a validação recusando qualquer outro lado ou altura |
| fazer a missão do P1 voar também com o app do Giovanni | `ponte_djibridge.py` e o app falso | vimos que o app não limita velocidade e religa o virtual stick a cada comando, então os limites foram para o notebook e a parada passou a ser no notebook antes da pausa. A leitura do protocolo foi conferida depois no código e na documentação do app |
| conferir os logs antes de usá-los como evidência | o rótulo do ambiente pelo endereço do app e o formato do log do `pairar` | os testes contra o app falso saíam marcados como voo real e o log do `pairar` não abria no gráfico, e os dois foram corrigidos antes de qualquer voo |
| redigir o relatório a partir da entrega de 27/11, do enunciado, do código e dos resultados | este texto e as tabelas | ⚠ revisão do grupo. Os números do drone vieram da ficha oficial da DJI [1], e os resultados, dos logs |

A consistência foi conferida assim: o modelo importa no SysON sem avisos e passa no script de portas e fluxos, a
estação passa nos 51 testes de `drone_system/tests/`, a `simulacao_p1/` passou pelo roteiro da seção 7.2 contra o
app falso, e a simulação foi refeita depois de cada mudança na missão. O que só o drone confirma está marcado com ⚠.

## 13. Referências

[1] DJI. DJI Mini 4 Pro: especificações. https://www.dji.com/br/mini-4-pro/specs. Acesso em 07/12/2026.

[2] DJI. DJI Product SDK Compatibility. Artigo 01700000763 do suporte da DJI (support.dji.com). Acesso em 26/11/2026.

[3] DJI. Android MSDK Version Release Notes, versões 5.20.1 (05/11/2026) e 5.21.0 (02/12/2026).
https://developer.dji.com/doc/mobile-sdk-tutorial/en/. Acesso em 06/12/2026.

[4] ECLIPSE FOUNDATION. Eclipse SysON, versão v2026.9.0. https://mbse-syson.org/.

[5] BOEHM, B. W. A spiral model of software development and enhancement. Computer, v. 21, n. 5, p. 61-72, 1988.

[6] GAT, E. On three-layer architectures. In: KORTENKAMP, D.; BONASSO, R. P.; MURPHY, R. (ed.). Artificial
Intelligence and Mobile Robots. Cambridge: MIT Press, 1998. p. 195-210.

[7] HARTLEY, R.; ZISSERMAN, A. Multiple View Geometry in Computer Vision. 2. ed. Cambridge: Cambridge University
Press, 2004.
