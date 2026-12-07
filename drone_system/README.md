# Sistema Modular de Controle e Supervisão de Drone — DJI Mini 4 Pro

Aplicação modular em Python (PC) para controle, percepção visual, supervisão de segurança e registro de telemetria do **DJI Mini 4 Pro** em ambiente interno (sem GNSS), atendendo aos dois projetos experimentais de PSI3442 sobre a **mesma arquitetura, mesma máquina de estados e mesmos módulos compartilhados**:

- **Projeto 1 (`config/project1_square.yaml`):** voo quadrado de familiarização `1,50 m × 1,50 m` a `1,80 m` (`A → B → C → D → retorno a A`), com `60 s` contínuos em cada um dos 4 vértices, reinício automático ao sair das tolerâncias T01 e pouso suave (`vz ≤ 0,50 m/s`).
- **Projeto 2 (`config/project2_balloons.yaml`):** busca e aproximação simbólica de balões por cor (OpenCV HSV), estimação híbrida de distância até o envelope das hélices (`0 < d ≤ 0,05 m` por `60 s` contínuos), recuo seguro e controle de balões já concluídos (sem duplicação — R04).

A troca entre projetos e entre **modo simulador** (`simulation`) e **modo voo real** (`dji_android`) é feita exclusivamente via arquivos **YAML** (requisito R01).

---

## 1. Requisitos e Instalação Reproduzível (R09)

- **Sistema operacional:** Windows 10/11 (PowerShell) ou Linux/macOS.
- **Python:** 3.11+ (validado em Python 3.13).

### Passo a passo (Windows PowerShell)

```powershell
# 1. Entrar na pasta do projeto
cd drone_system

# 2. Criar o ambiente virtual (pule se .venv já existir)
python -m venv .venv

# 3. Instalar as dependências enxutas
.\.venv\Scripts\pip.exe install -r requirements.txt
```

---

## 2. Estrutura do Projeto

```text
drone_system/
├── main.py                              # Ponto de entrada CLI (--config, --system, --backend, --headless)
├── requirements.txt                     # Dependências mínimas (PyYAML, numpy, opencv-python, PySide6, pytest)
├── pytest.ini                           # Configuração do pytest
├── config/
│   ├── system.yaml                      # Backend (simulation | dji_android), TCP/watchdog, segurança, logs
│   ├── project1_square.yaml             # Parâmetros do Projeto 1 (P01–P06, T01)
│   └── project2_balloons.yaml           # Parâmetros do Projeto 2 (R01–R09, HSV, calibração ótica)
├── docs/
│   ├── SPEC.md                          # Especificação de desenvolvimento
│   ├── requisitos_missoes.pdf           # Requisitos oficiais e arquitetura SysML
│   └── ANDROID_BRIDGE_PROTOCOL.md       # Contrato binário TCP/JSON/JPEG para o app Kotlin (Android Studio)
├── core/                                # Modelos de dados, ConfigLoader e MissionManager
├── states/                              # Máquina de estados explícita e tabela de transições
├── missions/                            # Estratégias SquareFlightMission e BalloonSearchMission
├── drone/                               # DroneInterface, factory, DroneSimulator e AndroidBridgeAdapter
├── communication/                       # Protocolo 9 bytes, DroneTCPServer (watchdog) e mock_android_client.py
├── perception/                          # BalloonDetector (HSV/OpenCV) e DistanceEstimator híbrido
├── control/                             # PositionController, ApproachController e VelocityLimiter
├── safety/                              # SafetySupervisor (volume seguro, bateria, staleness, COMM_LOST)
├── interface/                           # MissionWorker (QThread) e DroneControlWindow (PySide6)
├── logging_system/                      # TelemetryLogger não bloqueante (CSV + JSONL)
└── tests/                               # Suíte completa pytest (unitários, rede TCP, GUI headless, E2E)
```

---

## 3. Como Executar

### 3.1. Interface Gráfica em Modo Simulador

**Projeto 1 — Quadrado de Familiarização:**
```powershell
.\.venv\Scripts\python.exe main.py --config config/project1_square.yaml --system config/system.yaml
```

**Projeto 2 — Busca e Aproximação de Balões:**
```powershell
.\.venv\Scripts\python.exe main.py --config config/project2_balloons.yaml --system config/system.yaml
```

Na janela PySide6 você também pode alternar o arquivo YAML da missão pelo seletor superior (quando em `INIT` ou `COMPLETED`). O botão **EMERGÊNCIA / ABORTAR** executa parada imediata (`emergency_hover()`) em **1 clique sem janela de confirmação**.

---

### 3.2. Modo Voo Real / Teste em Rede Wi-Fi (PC ↔ Android)

1. Edite `config/system.yaml` e altere `backend: simulation` para `backend: dji_android` *(ou passe `--backend dji_android` na linha de comando)*.
2. Inicie a estação no PC:
   ```powershell
   .\.venv\Scripts\python.exe main.py --config config/project1_square.yaml --backend dji_android
   ```
3. Observe no terminal (e na barra superior da GUI) o **IP local do PC** (ex.: `192.168.137.1:5000` no Hotspot Wi-Fi) e a porta TCP aberta.
4. **Para testar a rede sem o drone real (dois terminais locais ou dois dispositivos na mesma rede Wi-Fi):**
   ```powershell
   # Mesmo PC (loopback):
   .\.venv\Scripts\python.exe communication/mock_android_client.py --host 127.0.0.1 --port 5000

   # Outro dispositivo na rede Wi-Fi / Hotspot do PC:
   .\.venv\Scripts\python.exe communication/mock_android_client.py --host 192.168.137.1 --port 5000
   ```
   Para simular falha de comunicação e testar o watchdog de `0,5 s`, adicione `--drop-after 8` ao comando acima.
5. Para implementar o cliente Kotlin real no Android Studio (DJI Mobile SDK v5), siga exatamente o contrato em `docs/ANDROID_BRIDGE_PROTOCOL.md`.

---

### 3.3. Execução Headless (Linha de Comando)

Útil para validações rápidas e geração de CSV sem interface gráfica:
```powershell
.\.venv\Scripts\python.exe main.py --config config/project1_square.yaml --headless --auto-start --max-duration 10
```

---

## 4. Testes Automatizados (`pytest`)

Execute toda a suíte (incluindo rede TCP real, percepção OpenCV, controladores e GUI PySide6 em modo headless):

```powershell
$env:QT_QPA_PLATFORM = 'offscreen'
.\.venv\Scripts\python.exe -m pytest
```

---

## 5. Logs de Telemetria e Eventos (R08)

Cada sessão cria dois arquivos na pasta configurada em `system.logging.output_dir` (padrão `logs/`):
- `<missao>_<timestamp>_telemetry.csv`: registro a `10 Hz` (via fila/thread dedicada) com `timestamp`, `mission_elapsed_s`, `state`, `connection_state`, `x`, `y`, `z`, `vx`, `vy`, `vz`, `yaw`, `battery_pct`, `position_valid`, comandos (`cmd_*`), `target_name`, `target_color`, `distance_est_m`, `distance_unc_m`, `distance_method`, `hold_elapsed_s`, `safety_severity`, `active_violations` e `event`.
- `<missao>_<timestamp>_events.jsonl`: histórico estruturado JSON por linha de transições da FSM, violações de segurança e ações do operador.

---

## 6. Checklist de Calibração Antes do Voo Real em Sala

Revise todos os campos marcados com `[CALIBRAR]` nos arquivos em `config/`:
- `config/system.yaml`: dimensões reais da sala (`safe_volume`), `obstacle_margin_m`, limites de velocidade (`max_vxy_mps`, `approach_max_vxy_mps`) e `watchdog_timeout_s`.
- `config/project2_balloons.yaml`: faixas `color_hsv_ranges` sob a iluminação real da sala, diâmetro real do balão (`balloon_diameter_m`), distância focal calibrada (`focal_length_px`) e offset câmera → ponta frontal das hélices (`camera_to_prop_offset_m`).
- **Controle remoto DJI:** confirmar failsafe configurado para **Hover/Land** (nunca RTH por GNSS) e piloto de segurança pronto para assumir manualmente.
