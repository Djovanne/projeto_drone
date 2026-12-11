#!/usr/bin/env python3
"""Teste automatizado de estabilidade do link TCP PC <-> Android (padrão 20 minutos).

Combina métricas de temporização do servidor Python (`DroneTCPServer`) com a captura
em tempo real da tag `PSI3442_WD` via `adb logcat`, gravando continuamente em CSV
e exibindo resumo estatístico (média, p95, máximo e disparos de watchdog).

Exemplos de uso (dentro de `drone_system/`):
    .venv\\Scripts\\python.exe scripts/test_20min_link.py --duration 1200 --csv logs/link_stability_20min.csv
    .venv\\Scripts\\python.exe scripts/test_20min_link.py --duration 15 --csv logs/link_stability_15s.csv
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime, timezone
import logging
import math
import os
from pathlib import Path
import queue
import re
import shutil
import subprocess
import sys
import threading
import time
from typing import Any, Optional

# Garante importação dos módulos de `drone_system/` ao executar via `python scripts/test_20min_link.py`
PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from communication.tcp_server import DroneTCPServer  # noqa: E402
from core.config_loader import ConfigLoader  # noqa: E402
from core.models import NetworkConfig  # noqa: E402

DEFAULT_SERIAL = "25f4aaa124057ece"
DEFAULT_DURATION_S = 1200.0
DEFAULT_CSV_PATH = Path("logs/link_stability_20min.csv")
DEFAULT_HEARTBEAT_S = 0.50
DEFAULT_WATCHDOG_S = 1.00
DEFAULT_PORT = 5000

CSV_COLUMNS = [
    "timestamp_iso",
    "elapsed_s",
    "pc_tx_interval_ms",
    "pc_rx_interval_ms",
    "android_rx_interval_ms",
    "android_wd_threshold_ms",
    "android_wd_tripped",
    "total_tx_pc",
    "total_rx_pc",
    "total_wd_trips",
]

RE_WD_RX = re.compile(
    r"\[WD_RX\]\s+dt_ms=(?P<dt>\d+(?:\.\d+)?)\s+threshold_ms=(?P<thr>\d+(?:\.\d+)?)"
)
RE_WD_TRIP = re.compile(
    r"\[WD_TRIP\]\s+elapsed_ms=(?P<elapsed>\d+(?:\.\d+)?)\s+threshold_ms=(?P<thr>\d+(?:\.\d+)?)"
)


def resolve_adb_executable(explicit_path: Optional[str] = None) -> str:
    """Localiza o executável `adb` no PATH ou no Android SDK local."""
    if explicit_path:
        return explicit_path

    found = shutil.which("adb")
    if found:
        return found

    candidates: list[Path] = []
    for env_var in ("ANDROID_HOME", "ANDROID_SDK_ROOT"):
        val = os.environ.get(env_var)
        if val:
            candidates.append(Path(val) / "platform-tools" / "adb.exe")
            candidates.append(Path(val) / "platform-tools" / "adb")

    local_app_data = os.environ.get("LOCALAPPDATA")
    if local_app_data:
        candidates.append(Path(local_app_data) / "Android" / "Sdk" / "platform-tools" / "adb.exe")

    candidates.append(Path.home() / "AppData" / "Local" / "Android" / "Sdk" / "platform-tools" / "adb.exe")

    # Tenta ler `sdk.dir` do projeto Android irmão (`../android_app/local.properties`)
    local_props = PROJECT_ROOT.parent / "android_app" / "local.properties"
    if local_props.is_file():
        try:
            for line in local_props.read_text(encoding="utf-8").splitlines():
                if line.strip().startswith("sdk.dir="):
                    raw_sdk = line.split("=", 1)[1].strip()
                    raw_sdk = raw_sdk.replace("\\:", ":").replace("\\\\", "\\")
                    candidates.append(Path(raw_sdk) / "platform-tools" / "adb.exe")
                    candidates.append(Path(raw_sdk) / "platform-tools" / "adb")
        except OSError:
            pass

    for candidate in candidates:
        if candidate.is_file():
            return str(candidate)

    return "adb"


def compute_stats(values: list[float]) -> Optional[dict[str, float]]:
    """Calcula contagem, média, p95 e máximo de uma lista de amostras (ms)."""
    if not values:
        return None
    ordered = sorted(values)
    n = len(ordered)
    mean_val = sum(ordered) / n
    p95_idx = min(n - 1, max(0, math.ceil(0.95 * n) - 1))
    return {
        "count": float(n),
        "mean": mean_val,
        "p95": ordered[p95_idx],
        "max": ordered[-1],
    }


def _fmt_opt_float(val: Optional[float], digits: int = 2) -> str:
    if val is None:
        return ""
    return f"{val:.{digits}f}"


def _format_mmss(seconds: float) -> str:
    sec_int = max(0, int(round(seconds)))
    return f"{sec_int // 60:02d}:{sec_int % 60:02d}"


class AdbWatchdogMonitor:
    """Thread leitora de `adb -s <serial> logcat -v epoch -s PSI3442_WD`."""

    def __init__(
        self,
        adb_exe: str,
        serial: str,
        on_event: Any,
    ) -> None:
        self._adb_exe = adb_exe
        self._serial = serial
        self._on_event = on_event
        self._stop_event = threading.Event()
        self._proc: Optional[subprocess.Popen[str]] = None
        self._thread: Optional[threading.Thread] = None
        self.start_error: Optional[str] = None

    def clear_logcat(self) -> bool:
        try:
            res = subprocess.run(
                [self._adb_exe, "-s", self._serial, "logcat", "-c"],
                capture_output=True,
                text=True,
                timeout=5.0,
                check=False,
            )
            return res.returncode == 0
        except OSError:
            return False

    def start(self) -> None:
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._run,
            name="AdbLogcat-PSI3442_WD",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        proc = self._proc
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=2.0)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    proc.kill()
                    proc.wait(timeout=1.0)
                except OSError:
                    pass
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.5)

    def _run(self) -> None:
        cmd = [
            self._adb_exe,
            "-s",
            self._serial,
            "logcat",
            "-v",
            "epoch",
            "-s",
            "PSI3442_WD",
        ]
        try:
            self._proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                encoding="utf-8",
                errors="replace",
                bufsize=1,
            )
        except OSError as exc:
            self.start_error = f"Falha ao iniciar ADB logcat ({cmd[0]}): {exc}"
            print(f"[AVISO ADB] {self.start_error}", flush=True)
            return

        stdout = self._proc.stdout
        if stdout is None:
            return

        for raw_line in stdout:
            if self._stop_event.is_set():
                break
            line = raw_line.strip()
            if not line:
                continue

            m_rx = RE_WD_RX.search(line)
            if m_rx is not None:
                self._on_event(
                    {
                        "kind": "wd_rx",
                        "android_dt_ms": float(m_rx.group("dt")),
                        "threshold_ms": float(m_rx.group("thr")),
                    }
                )
                continue

            m_trip = RE_WD_TRIP.search(line)
            if m_trip is not None:
                self._on_event(
                    {
                        "kind": "wd_trip",
                        "android_elapsed_ms": float(m_trip.group("elapsed")),
                        "threshold_ms": float(m_trip.group("thr")),
                    }
                )


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Teste automatizado de estabilidade TCP PC <-> Galaxy Note 9 com "
            "métricas do servidor Python e captura simultânea de PSI3442_WD via ADB logcat."
        )
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=DEFAULT_DURATION_S,
        help="Duração do ensaio em segundos após a conexão (padrão: 1200 s = 20 min).",
    )
    parser.add_argument(
        "--csv",
        type=Path,
        default=DEFAULT_CSV_PATH,
        help="Caminho do arquivo CSV de saída (padrão: logs/link_stability_20min.csv).",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=DEFAULT_PORT,
        help="Porta TCP de escuta no PC (padrão: 5000).",
    )
    parser.add_argument(
        "--heartbeat",
        type=float,
        default=DEFAULT_HEARTBEAT_S,
        help="Intervalo de heartbeat PC -> Android em segundos (padrão: 0.50 s).",
    )
    parser.add_argument(
        "--watchdog",
        type=float,
        default=DEFAULT_WATCHDOG_S,
        help="Timeout de watchdog no servidor Python em segundos (padrão: 1.00 s).",
    )
    parser.add_argument(
        "--serial",
        type=str,
        default=DEFAULT_SERIAL,
        help=f"Serial ADB do Galaxy Note 9 (padrão: {DEFAULT_SERIAL}).",
    )
    parser.add_argument(
        "--adb",
        type=str,
        default=None,
        help="Caminho explícito do executável adb (opcional; detectado automaticamente).",
    )
    parser.add_argument(
        "--system-config",
        type=Path,
        default=PROJECT_ROOT / "config" / "system.yaml",
        help="Arquivo system.yaml base (padrão: config/system.yaml).",
    )
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    logging.basicConfig(
        level=logging.WARNING,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )

    duration_s = max(1.0, float(args.duration))
    csv_path = args.csv if args.csv.is_absolute() else (PROJECT_ROOT / args.csv)
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    # Carrega base de system.yaml quando disponível, aplicando overrides do ensaio
    frame_w, frame_h = 640, 360
    host = "0.0.0.0"
    if args.system_config.is_file():
        try:
            base_cfg = ConfigLoader.load_system_config(args.system_config)
            host = base_cfg.network.host
            frame_w = base_cfg.network.frame_width
            frame_h = base_cfg.network.frame_height
        except Exception:
            pass

    hb_s = max(0.05, float(args.heartbeat))
    wd_s = max(hb_s + 0.1, float(args.watchdog))
    net_cfg = NetworkConfig(
        host=host,
        port=int(args.port),
        watchdog_timeout_s=wd_s,
        connect_timeout_s=5.0,
        heartbeat_interval_s=hb_s,
        frame_width=frame_w,
        frame_height=frame_h,
    )

    adb_exe = resolve_adb_executable(args.adb)

    # Estado compartilhado para gravação contínua e resumo estatístico
    state_lock = threading.Lock()
    row_queue: queue.Queue[dict[str, Any]] = queue.Queue()
    test_started_mono: list[Optional[float]] = [None]

    pc_tx_samples: list[float] = []
    pc_rx_samples: list[float] = []
    android_rx_samples: list[float] = []

    latest_android_dt_ms: list[Optional[float]] = [None]
    latest_android_thr_ms: list[Optional[float]] = [None]
    total_wd_trips: list[int] = [0]

    server: Optional[DroneTCPServer] = None

    def _enqueue_snapshot(
        *,
        pc_tx_ms: Optional[float],
        pc_rx_ms: Optional[float],
        android_dt_ms: Optional[float],
        android_thr_ms: Optional[float],
        android_wd_tripped: int,
        total_tx_pc: int,
        total_rx_pc: int,
        wd_trips_total: int,
    ) -> None:
        t0 = test_started_mono[0]
        if t0 is None:
            return
        now_mono = time.monotonic()
        elapsed = max(0.0, now_mono - t0)
        ts_iso = datetime.now(timezone.utc).astimezone().isoformat(timespec="milliseconds")
        row_queue.put(
            {
                "timestamp_iso": ts_iso,
                "elapsed_s": f"{elapsed:.3f}",
                "pc_tx_interval_ms": _fmt_opt_float(pc_tx_ms, 2),
                "pc_rx_interval_ms": _fmt_opt_float(pc_rx_ms, 2),
                "android_rx_interval_ms": _fmt_opt_float(android_dt_ms, 2),
                "android_wd_threshold_ms": _fmt_opt_float(android_thr_ms, 1),
                "android_wd_tripped": int(android_wd_tripped),
                "total_tx_pc": int(total_tx_pc),
                "total_rx_pc": int(total_rx_pc),
                "total_wd_trips": int(wd_trips_total),
            }
        )

    def _on_pc_metric(metric: dict[str, Any]) -> None:
        if test_started_mono[0] is None:
            return
        direction = metric.get("direction")
        dt_tx = metric.get("dt_tx_ms")
        dt_rx = metric.get("dt_rx_ms")
        with state_lock:
            if direction == "tx" and isinstance(dt_tx, (int, float)):
                pc_tx_samples.append(float(dt_tx))
            elif direction == "rx" and isinstance(dt_rx, (int, float)):
                pc_rx_samples.append(float(dt_rx))

            if direction == "tx":
                _enqueue_snapshot(
                    pc_tx_ms=dt_tx if isinstance(dt_tx, (int, float)) else None,
                    pc_rx_ms=dt_rx if isinstance(dt_rx, (int, float)) else None,
                    android_dt_ms=latest_android_dt_ms[0],
                    android_thr_ms=latest_android_thr_ms[0],
                    android_wd_tripped=0,
                    total_tx_pc=int(metric.get("total_tx_pc", 0)),
                    total_rx_pc=int(metric.get("total_rx_pc", 0)),
                    wd_trips_total=total_wd_trips[0],
                )

    def _on_android_event(evt: dict[str, Any]) -> None:
        if test_started_mono[0] is None or server is None:
            return
        snap = server.get_metrics_snapshot()
        kind = evt.get("kind")
        with state_lock:
            thr = evt.get("threshold_ms")
            if isinstance(thr, (int, float)):
                latest_android_thr_ms[0] = float(thr)

            if kind == "wd_rx":
                dt_val = float(evt["android_dt_ms"])
                latest_android_dt_ms[0] = dt_val
                android_rx_samples.append(dt_val)
                _enqueue_snapshot(
                    pc_tx_ms=snap["dt_tx_ms"],
                    pc_rx_ms=snap["dt_rx_ms"],
                    android_dt_ms=dt_val,
                    android_thr_ms=latest_android_thr_ms[0],
                    android_wd_tripped=0,
                    total_tx_pc=int(snap["total_tx_pc"]),
                    total_rx_pc=int(snap["total_rx_pc"]),
                    wd_trips_total=total_wd_trips[0],
                )
            elif kind == "wd_trip":
                elapsed_ms = float(evt["android_elapsed_ms"])
                latest_android_dt_ms[0] = elapsed_ms
                total_wd_trips[0] += 1
                print(
                    f"\n[ALERTA ANDROID] WATCHDOG DISPARADO! elapsed_ms={elapsed_ms:.0f} "
                    f"threshold_ms={latest_android_thr_ms[0] or 0:.0f} "
                    f"(total_wd_trips={total_wd_trips[0]})",
                    flush=True,
                )
                _enqueue_snapshot(
                    pc_tx_ms=snap["dt_tx_ms"],
                    pc_rx_ms=snap["dt_rx_ms"],
                    android_dt_ms=elapsed_ms,
                    android_thr_ms=latest_android_thr_ms[0],
                    android_wd_tripped=1,
                    total_tx_pc=int(snap["total_tx_pc"]),
                    total_rx_pc=int(snap["total_rx_pc"]),
                    wd_trips_total=total_wd_trips[0],
                )

    server = DroneTCPServer(
        config=net_cfg,
        announce_console=True,
        on_link_metric=_on_pc_metric,
    )
    adb_monitor = AdbWatchdogMonitor(
        adb_exe=adb_exe,
        serial=args.serial,
        on_event=_on_android_event,
    )

    if not server.start():
        print(
            f"[ERRO] Não foi possível iniciar o servidor TCP na porta {args.port}. "
            "Verifique se outra instância (ex.: EstacaoDrone.exe) está usando a porta.",
            file=sys.stderr,
            flush=True,
        )
        return 1

    print(
        f"[Config] Heartbeat PC -> Android: {hb_s * 1000.0:.0f} ms ({1.0 / hb_s:.2f} Hz) | "
        f"Watchdog PC: {wd_s * 1000.0:.0f} ms | Duração: {duration_s:.0f} s | "
        f"ADB: {adb_exe} (serial={args.serial})",
        flush=True,
    )
    print(f"[Config] CSV de saída: {csv_path}", flush=True)

    # Limpa o buffer antigo do logcat antes da conexão para evitar dados residuais
    adb_monitor.clear_logcat()

    print("", flush=True)
    print(
        ">>> AGUARDANDO CONEXÃO: Abra o app no Galaxy Note 9, confira Watchdog = 1000 ms "
        "e toque em 'Conectar ao PC' <<<",
        flush=True,
    )
    print("(Aguardando sem limite de tempo; pressione Ctrl+C para cancelar.)", flush=True)

    interrupted = False
    rows_written = 0
    actual_duration_s = 0.0

    try:
        # Espera indefinidamente pelo handshake humano + primeiro pacote TEL do celular
        while not server.is_communication_healthy():
            time.sleep(0.05)

        client_addr = server.client_address
        print(
            f"\n>>> CONEXÃO ESTABELECIDA ({client_addr[0]}:{client_addr[1]}). "
            f"Iniciando cronômetro de {duration_s:.0f} s e captura ADB (PSI3442_WD)... <<<",
            flush=True,
        )

        t_start = time.monotonic()
        test_started_mono[0] = t_start
        adb_monitor.start()

        with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=CSV_COLUMNS)
            writer.writeheader()
            csv_file.flush()

            last_status_print = t_start
            last_flush = t_start
            deadline = t_start + duration_s

            while True:
                now = time.monotonic()
                remaining = deadline - now
                if remaining <= 0.0:
                    break

                # Drena todas as linhas enfileiradas de eventos PC TX / Android WD
                while True:
                    try:
                        row = row_queue.get_nowait()
                    except queue.Empty:
                        break
                    writer.writerow(row)
                    rows_written += 1

                if (now - last_flush) >= 1.0:
                    csv_file.flush()
                    last_flush = now

                if (now - last_status_print) >= 5.0:
                    snap = server.get_metrics_snapshot()
                    with state_lock:
                        a_dt = latest_android_dt_ms[0]
                        a_thr = latest_android_thr_ms[0]
                        wd_n = total_wd_trips[0]
                    elapsed = now - t_start
                    print(
                        f"[{_format_mmss(elapsed)} / {_format_mmss(duration_s)}] "
                        f"TX_PC={snap['total_tx_pc']} | RX_PC={snap['total_rx_pc']} | "
                        f"pc_tx={_fmt_opt_float(snap['dt_tx_ms'], 1) or '--'} ms | "
                        f"pc_rx={_fmt_opt_float(snap['dt_rx_ms'], 1) or '--'} ms | "
                        f"android_rx={_fmt_opt_float(a_dt, 1) or '--'} ms "
                        f"(thr={_fmt_opt_float(a_thr, 0) or '--'} ms) | "
                        f"wd_trips={wd_n}",
                        flush=True,
                    )
                    last_status_print = now

                time.sleep(min(0.1, max(0.01, remaining)))

            # Drena pendências finais antes de fechar o arquivo
            while True:
                try:
                    row = row_queue.get_nowait()
                except queue.Empty:
                    break
                writer.writerow(row)
                rows_written += 1
            csv_file.flush()

        actual_duration_s = time.monotonic() - t_start

    except KeyboardInterrupt:
        interrupted = True
        if test_started_mono[0] is not None:
            actual_duration_s = time.monotonic() - test_started_mono[0]
        print("\n[INFO] Interrompido pelo usuário (Ctrl+C). Encerrando com segurança...", flush=True)
    finally:
        adb_monitor.stop()
        final_snap = server.get_metrics_snapshot()
        server.stop()

    # Resumo estatístico final
    with state_lock:
        tx_stats = compute_stats(pc_tx_samples)
        rx_stats = compute_stats(pc_rx_samples)
        and_stats = compute_stats(android_rx_samples)
        wd_total = total_wd_trips[0]
        last_thr = latest_android_thr_ms[0]

    def _fmt_stats(label: str, st: Optional[dict[str, float]]) -> str:
        if st is None:
            return f"  {label:<28}: sem amostras"
        return (
            f"  {label:<28}: n={int(st['count']):<6d} | "
            f"média={st['mean']:7.2f} ms | p95={st['p95']:7.2f} ms | máx={st['max']:7.2f} ms"
        )

    print("\n" + "=" * 78, flush=True)
    status_tag = "INTERROMPIDO (Ctrl+C)" if interrupted else "CONCLUÍDO"
    print(f"RESUMO DO TESTE DE ESTABILIDADE TCP ({status_tag})", flush=True)
    print("=" * 78, flush=True)
    print(f"  Duração efetiva             : {actual_duration_s:.1f} s (alvo {duration_s:.0f} s)", flush=True)
    print(f"  Arquivo CSV gravado         : {csv_path} ({rows_written} linhas)", flush=True)
    print(f"  Total TX (PC -> Android)    : {final_snap['total_tx_pc']}", flush=True)
    print(f"  Total RX (Android -> PC)    : {final_snap['total_rx_pc']}", flush=True)
    print(
        f"  Watchdog Android threshold  : {_fmt_opt_float(last_thr, 0) or 'N/A'} ms",
        flush=True,
    )
    print(f"  Total disparos Watchdog     : {wd_total}", flush=True)
    print(_fmt_stats("PC TX interval (heartbeat)", tx_stats), flush=True)
    print(_fmt_stats("PC RX interval (TEL/ACK)", rx_stats), flush=True)
    print(_fmt_stats("Android RX interval (WD_RX)", and_stats), flush=True)
    if adb_monitor.start_error:
        print(f"  Aviso ADB                   : {adb_monitor.start_error}", flush=True)
    print("=" * 78, flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
