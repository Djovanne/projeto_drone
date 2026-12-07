# Especificação de Desenvolvimento — Aplicação Modular de Controle e Supervisão de Drone (DJI Mini 4 Pro)

## 1. Papel e objetivo
Atue como um engenheiro de software sênior especializado em Python, sistemas embarcados, robótica, sistemas de controle e arquitetura de software.

Quero desenvolver uma aplicação modular em Python rodando no PC para controlar e supervisionar um drone **DJI Mini 4 Pro**, operando tanto em **modo simulador** quanto em **modo voo real** (conectado via Wi-Fi a um aplicativo Android intermediário, que por sua vez se conecta ao controle remoto da DJI via cabo USB).

O sistema deverá atender a dois projetos experimentais diferentes (Projeto 1: voo quadrado de familiarização; Projeto 2: busca e aproximação de balões), utilizando a **mesma arquitetura, a mesma máquina de estados e os mesmos módulos compartilhados**.

A seleção da missão e do backend (`simulation` ou `dji_android`) deverá ocorrer por meio de arquivos externos de configuração em **YAML**, sem necessidade de modificar o código-fonte.

O documento com os requisitos oficiais das missões está em:
- `docs/requisitos_missoes.pdf` *(ou `docs/P2_PSI3442_2026_v2_5.docx`, verifique o arquivo presente na pasta `docs/`)*

Leia e analise o documento antes de definir os parâmetros e comportamentos específicos. Não invente valores que não estejam especificados. Quando algum requisito estiver ausente ou ambíguo, identifique-o e solicite esclarecimento.

---

## 2. Objetivo arquitetural
A aplicação deve separar claramente:
- Inicialização e configuração do sistema.
- Gerenciamento da missão (`MissionManager`).
- Máquina de estados explícita.
- Estratégias específicas de cada missão (`SquareFlightMission` e `BalloonSearchMission`).
- Interface abstrata de comunicação com o drone (`DroneInterface`).
- Simulação do drone (`DroneSimulator`).
- Adaptador funcional de ponte PC ↔ Android (`AndroidBridgeAdapter`) para o DJI Mini 4 Pro.
- Camada de comunicação de rede (TCP/JSON + frames JPEG via Wi-Fi).
- Percepção e processamento de imagens (OpenCV).
- Controladores de movimento.
- Supervisão de segurança (`SafetySupervisor`).
- Interface gráfica enxuta (PySide6).
- Registro de telemetria e eventos (CSV + log estruturado).

A lógica da missão não deve depender do hardware utilizado. O mesmo gerenciador de missões e a mesma máquina de estados devem funcionar tanto com o simulador quanto com o adaptador Android/DJI. Evite duplicação de código.

---

## 3. Ambiente de desenvolvimento
- Utilize Python e o ambiente virtual `.venv` já criado na raiz do projeto.
- Interpretador: `.venv/Scripts/python.exe` (Windows / PowerShell).
- Não crie outro ambiente virtual.
- Mantenha um `requirements.txt` enxuto apenas com as dependências necessárias (`pyyaml`, `PySide6`, `opencv-python`, `numpy`, `pytest`, etc.).
- Utilize type hints, dataclasses, classes/interfaces bem definidas, tratamento de exceções, logging e testes automatizados com `pytest`.
- Documentação em português técnico consistente.

---

## 4. Arquitetura principal

### 4.1. Main / Application (`main.py`)
Responsável por:
1. Ler argumentos de execução e identificar o arquivo YAML da missão.
2. Carregar e validar as configurações (`ConfigLoader`).
3. Inicializar o backend selecionado (`simulation` ou `dji_android`).
4. Inicializar `SafetySupervisor`, `MissionManager`, `TelemetryLogger` e a interface gráfica (PySide6).
5. Iniciar os serviços e encerrar o sistema de maneira segura.

### 4.2. Mission Manager
Gerenciador central de missões responsável por:
- Controlar o ciclo de vida da missão e a máquina de estados.
- Receber eventos internos, telemetria, resultados de percepção, alertas do `SafetySupervisor` e comandos do operador.
- Consultar a estratégia da missão ativa (`MissionStrategy`).
- Enviar comandos através da `DroneInterface`, sem conhecer detalhes do simulador ou do Android/DJI.

### 4.3. Máquina de estados
Implemente uma máquina de estados explícita e orientada a eventos, contemplando os estados do documento de requisitos:
- `INIT` (Initialization / Wait)
- `TAKEOFF`
- `SEARCH_OR_MOVE` (deslocamento entre waypoints ou busca de balões)
- `APPROACH` (aproximação controlada do alvo)
- `HOLD` (permanência contínua com temporizador de 60 s; deve reiniciar a contagem se sair das tolerâncias definidas no documento)
- `RETREAT` (afastamento após confirmação do alvo)
- `WAIT_RECOVERY` (espera/recuperação em falhas recuperáveis)
- `RETURN` (retorno ao ponto inicial)
- `SOFT_LANDING` (pouso suave com controle de velocidade vertical)
- `EMERGENCY_ABORT` / `SAFE_TERMINATION` (parada imediata em voo pairado, encerramento da missão e transição segura para retorno ou pouso)

Cada estado deve definir condições de entrada, ações, condições de saída, transições por eventos, tratamento de falhas e timeouts quando aplicáveis.

### 4.4. Estratégias das missões (`MissionStrategy`)
- `SquareFlightMission`: fornece waypoints do quadrado (1,50 m × 1,50 m a 1,80 m de altura), tolerâncias e sequência de permanências (P01 a P06).
- `BalloonSearchMission`: consome resultados estruturados do módulo de percepção para buscar, selecionar, aproximar (0 < d ≤ 0,05 m por 60 s contínuos), confirmar e afastar-se dos balões (R01 a R09).

---

## 5. Abstração do drone e Comunicação PC ↔ Android (Prioridade Alta)

### 5.1. `DroneInterface`
Interface abstrata com operações comuns:
- `connect()` / `disconnect()`
- `takeoff()` / `land()` / `return_to_home()`
- `send_velocity_command(vx, vy, vz, yaw_rate)`
- `emergency_hover()` (zera velocidades imediatamente e mantém pairado)
- `get_telemetry()` (posição, altitude, velocidades, orientação, bateria, timestamp)
- `get_latest_frame()` (frame da câmera, quando disponível)

### 5.2. `DroneSimulator`
Simulador leve em Python (evoluindo a lógica de cinemática simplificada com limites de velocidade/aceleração) que simula posição, altitude, velocidade, bateria, estados de voo e geração de frames simulados para testes offline.

### 5.3. `AndroidBridgeAdapter` e Camada de Comunicação (Wi-Fi / TCP)
Como a conexão com o celular será testada imediatamente via rede Wi-Fi local (Hotspot entre PC e celular, com o celular conectado ao controle DJI via USB), implemente a camada de comunicação de forma **funcional e pronta para teste em rede**:
- **Protocolo:** TCP sobre Wi-Fi local com mensagens **JSON** delimitadas (com `timestamp` em todas as mensagens) e canal/payload para frames **JPEG** da câmera.
- **Modularização:** separar definição de mensagens, serialização/desserialização, gerenciamento de conexão, envio de comandos, recepção de telemetria/vídeo e tratamento de desconexão.
- **Watchdog de comunicação:** se o celular parar de enviar telemetria ou perder conexão por mais do que o timeout configurado (ex.: 0,5 s), sinalizar falha imediatamente ao `SafetySupervisor` e acionar estado seguro.
- **Script de teste (`mock_android_client.py`):** inclua um simulador do aplicativo Android em Python que se conecte via TCP/Wi-Fi ao PC enviando telemetria e frames JPEG de teste, permitindo validar a rede entre dois terminais ou dispositivos antes do voo real.
- **Nota sobre SDK DJI:** não invente APIs proprietárias da DJI dentro do código Python; o Python envia comandos genéricos de alto nível (`takeoff`, `land`, `velocity`, `emergency_hover`) que serão traduzidos pelo app Android para o DJI Mobile SDK V5.

---

## 6. Percepção, Controle e Supervisão de Segurança

### 6.1. Percepção (`perception/`)
- Detecção e classificação de balões por cor (OpenCV), estimativa da posição do alvo na imagem e estimativa de distância (explicitando parâmetros necessários como diâmetro conhecido do balão e distância focal da câmera).
- Completamente desacoplada da máquina de estados.

### 6.2. Controle (`control/`)
- Controladores separados para posição/waypoints, aproximação de alvo e limitação de velocidade/aceleração.

### 6.3. Supervisão de Segurança (`safety/SafetySupervisor`)
Monitora continuamente:
- Atualidade da telemetria (staleness/timeout) e estado da conexão Wi-Fi.
- Nível de bateria.
- Limites do volume seguro da sala (paredes, teto, piso) e limites de velocidade.
- Bloqueia envio de comandos de movimento se os dados estiverem ausentes, inválidos ou desatualizados.

---

## 7. Interface Gráfica (PySide6 — Enxuta e Operacional)
Priorize uma interface limpa, responsiva e sem sobrecarga visual (evite gráficos 3D pesados em tempo real na GUI; o plot da trajetória pode continuar sendo gerado a partir do CSV pós-voo).

Deve exibir:
- Estado atual da máquina de estados e estado da conexão (PC ↔ Android).
- Telemetria essencial: posição $(x, y, z)$, altitude, velocidade, bateria e temporizador de `HOLD`.
- Feed de imagem/vídeo da câmera (com overlay simples de detecção do balão, quando aplicável).
- Painel de eventos/alertas recentes.

Controles obrigatórios:
- Selecionar missão (YAML) e botão **Iniciar Missão** (com confirmação).
- Botões de **Retorno** e **Pouso Suave**.
- **Botão de EMERGÊNCIA / ABORTAR (vermelho, destaque máximo, SEM janela de confirmação):** ação imediata de 1 clique que envia `emergency_hover()`, interrompe a missão atual e leva o sistema para o estado seguro de pairado de fim de missão / retorno controlado.

A GUI não deve executar lógica de missão nem bloquear o loop de controle (use `QThread` / sinais Qt ou arquitetura assíncrona limpa).

---

## 8. Registro de Dados e Configurações YAML
- **Logging (`logging_system/`):** gravação não bloqueante em CSV (telemetria, comandos, estado, hold_elapsed, eventos) e log estruturado de erros/alertas com timestamp.
- **YAML (`config/`):**
  - `config/system.yaml`: backend (`simulation` ou `dji_android`), IP/porta TCP, frequências, logging.
  - `config/project1_square.yaml`: parâmetros do Projeto 1 (extraídos do documento de requisitos).
  - `config/project2_balloons.yaml`: parâmetros do Projeto 2 (cores-alvo, distância de 5 cm, 60 s, etc.).
- **`ConfigLoader`:** valida estrutura, tipos, campos obrigatórios e intervalos; impede execução se a configuração for inválida.

---

## 9. Estrutura sugerida do projeto
```text
drone_system/
├── main.py
├── requirements.txt
├── README.md
├── config/
├── docs/
├── core/
├── missions/
├── states/
├── drone/
│   ├── simulator/
│   └── android_bridge/
├── communication/
├── perception/
├── control/
├── safety/
├── interface/
├── logging_system/
└── tests/
```
Não crie arquivos vazios apenas para preencher a estrutura.

---

## 10. Processo de desenvolvimento por etapas (Cronograma Acelerado)

O desenvolvimento será conduzido em etapas curtas. **Ao terminar cada etapa**, informe arquivos criados/modificados, decisões técnicas, execute os testes pertinentes (`pytest`) e **aguarde minha aprovação antes de avançar**.

### Etapa 1 — Análise e planejamento (COMECE APENAS POR AQUI)
Antes de escrever ou criar qualquer arquivo de código:
1. Leia o documento de requisitos em `docs/`.
2. Identifique requisitos comuns, diferenças entre os dois projetos, parâmetros configuráveis e eventuais ambiguidades.
3. Apresente a arquitetura, estrutura de diretórios, diagrama da máquina de estados e protocolo TCP/JSON/JPEG proposto para a ponte com o Android.
4. **Não escreva código ainda. Aguarde minha aprovação.**

### Etapa 2 — Estrutura, modelos de dados e configuração YAML
- Criar estrutura do projeto, `requirements.txt`, modelos de dados, `ConfigLoader` e os arquivos YAML iniciais + testes.

### Etapa 3 — Abstração do drone, Simulador e Ponte TCP/Wi-Fi (Android)
- Implementar `DroneInterface`, `DroneSimulator`, camada `communication/` (TCP/JSON/JPEG com watchdog), `AndroidBridgeAdapter` e o script `mock_android_client.py`.
- Testar a comunicação de rede em dois terminais.

### Etapa 4 — Máquina de estados, MissionManager, Estratégias e Segurança
- Implementar máquina de estados, `MissionManager`, `SquareFlightMission`, `BalloonSearchMission`, `SafetySupervisor` e `TelemetryLogger`.
- Testar ambas as missões no simulador e via ponte TCP mockada.

### Etapa 5 — Percepção, Controle e Interface Gráfica (PySide6)
- Implementar módulos de percepção (OpenCV), controladores de movimento e a GUI PySide6 com feed de câmera, telemetria e **Botão de Emergência de 1 clique**.

### Etapa 6 — Validação final e testes integrados
- Executar toda a suíte `pytest` e demonstrar a alternância entre Projeto 1 e Projeto 2 apenas via YAML, tanto no simulador quanto conectado ao `mock_android_client.py` via TCP.