"""Testes da ponte com o drone, um de cada vez, antes da missão.

    python teste_ponte.py ler       telemetria por 10 s, com o drone no chão
    python teste_ponte.py foto      salva um quadro da câmera
    python teste_ponte.py eixos     decola e confere a direção de cada eixo
    python teste_ponte.py pairar    decola e paira 60 s em (0; 0; 1,80)

Sem opção, o teste espera o app djibridge conectar no notebook pela porta 5000. Com o app reserva ponte-dji-g08,
use --app ponte --ip <IP do celular>, com o IP da tela do app. Os dois últimos testes voam: só com a área livre e
alguém com o controle na mão. Com o djibridge, primeiro Ctrl+C aqui e depois a pausa do controle, porque ele
religa o virtual stick a cada comando que chega do notebook. Com o nosso app, a pausa sozinha já basta.
"""

import argparse
import csv
import math
import statistics
import time
from pathlib import Path

from drone_sim import MissionAborted, clamp, load_config, within_tolerance
from ponte import (BridgeError, DjiDrone, add_bridge_arguments, confirm_flight, local_to_ned, ned_to_local,
                   open_bridge, stick_from_ned)

AXIS_SPEED_M_S = 0.2
AXIS_TIME_S = 2.0
MIN_DISPLACEMENT_M = 0.1
MAX_DIRECTION_ERROR_DEG = 30.0
# Above this, the README's noise study says the T01 hold timer stops closing without a filter.
VZ_NOISE_LIMIT_M_S = 0.02


class TestStopped(Exception):
    """Something the drone reported (battery, telemetry) ended the test early. The drone still lands normally."""


class FlightTest:
    """Takeoff, a 10 Hz command loop and landing around DjiDrone, for the flight tests."""

    def __init__(self, bridge, cfg):
        self.cfg = cfg
        self.drone = DjiDrone(bridge, cfg)
        self.dt = 1.0 / cfg.loop_hz
        self.t = 0.0

    def tick(self, velocity):
        """Send one command, wait one period and return the new reading."""
        self.drone.command(velocity)
        self.t += self.dt
        self.drone.step(self.t)
        problem = self.drone.problem()
        if problem:
            raise TestStopped(problem)
        return self.drone.read()

    def controller(self, target):
        """The mission's proportional controller, with its speed limits."""
        (x, y, z), _ = self.drone.read()
        tx, ty, tz = target
        return (clamp(tx - x, self.cfg.max_horizontal_speed_m_s),
                clamp(ty - y, self.cfg.max_horizontal_speed_m_s),
                clamp(tz - z, self.cfg.max_vertical_speed_m_s))

    def go_to(self, target, limit_s):
        for _ in range(round(limit_s / self.dt)):
            position, velocity = self.tick(self.controller(target))
            if within_tolerance(self.cfg, target, position, velocity):
                return
        raise TestStopped(f"não chegou em {target} em {limit_s:.0f} s")

    def hold_still(self, seconds):
        for _ in range(round(seconds / self.dt)):
            self.tick((0.0, 0.0, 0.0))

    def land(self, limit_s=60.0):
        print("Pousando...")
        self.drone.start_landing()
        for _ in range(round(limit_s / self.dt)):
            self.t += self.dt
            self.drone.step(self.t)
            if self.drone.landed(None, None):
                speed = self.drone.touchdown_speed()
                if speed is None:
                    print("Pousou, mas sem leitura de altura abaixo de 0,3 m para medir a velocidade do toque.")
                else:
                    print(f"Pousou. Maior velocidade vertical nos últimos 0,3 m da descida: {speed:.2f} m/s")
                return speed
        print(f"O drone não pousou em {limit_s:.0f} s. Pouse pelo controle.")
        return None


def read_telemetry(bridge, cfg, args):
    print(f"Conectado ao app: {bridge.hello}")
    print(f"Lendo a telemetria por {args.segundos:.0f} s...")
    samples = []
    arrivals = []
    end = time.monotonic() + args.segundos
    while time.monotonic() < end:
        samples.append(bridge.wait_telemetry())
        arrivals.append(time.monotonic())
    last = samples[-1]
    gaps = [b - a for a, b in zip(arrivals, arrivals[1:])] or [0.0]
    print(f"{len(samples)} mensagens, {len(samples) / args.segundos:.1f} por segundo, maior intervalo entre duas "
          f"{max(gaps):.3f} s, intervalos acima de 0,5 s: {sum(g > 0.5 for g in gaps)}")
    for key in ("registered", "connected", "flying", "motors_on", "battery_pct", "flight_mode", "stick_active",
                "authority", "authority_reason"):
        print(f"  {key}: {last.get(key)}")
    print(f"  {'campo':<9} {'média':>9} {'desvio':>9} {'mínimo':>9} {'máximo':>9}  nulos")
    for key in ("alt_m", "tof_m", "vn", "ve", "vd", "yaw_deg", "north_m", "east_m"):
        values = [s[key] for s in samples if s.get(key) is not None]
        nulls = len(samples) - len(values)
        if values:
            print(f"  {key:<9} {statistics.fmean(values):9.3f} {statistics.pstdev(values):9.3f} "
                  f"{min(values):9.3f} {max(values):9.3f}  {nulls}")
        else:
            print(f"  {key:<9} {'sem valor':>9} {'':>9} {'':>9} {'':>9}  {nulls}")
    # None means the app does not report it, and djibridge does not report registration.
    if last.get("registered") is False:
        print("O app não está registrado no SDK da DJI: confira a App Key e a internet do celular na primeira vez.")
    if not last.get("connected"):
        print("O app não vê o drone, ou ainda não recebeu velocidade e altura dele: controle no USB do celular, "
              "drone ligado e o DJI Fly fechado.")


def save_frame(bridge, cfg, args):
    header, jpeg = bridge.frame()
    Path(args.saida).write_bytes(jpeg)
    print(f"Quadro de {header['width']}x{header['height']}, {len(jpeg)} bytes, salvo em {args.saida}")


def body_to_ned(forward, right, heading_deg):
    c = math.cos(math.radians(heading_deg))
    s = math.sin(math.radians(heading_deg))
    return forward * c - right * s, forward * s + right * c


# Ways the drone could read the stick message. Each gives the (north, east) direction the drone would move in for
# a given roll, pitch and heading. The first is what DroneLink.kt and stick_from_ned assume.
AXIS_HYPOTHESES = [
    ("pitch = leste e roll = norte, como o app supõe", lambda r, p, h: (r, p)),
    ("pitch e roll trocados (pitch = norte e roll = leste)", lambda r, p, h: (p, r)),
    ("sinal do pitch invertido (pitch = oeste)", lambda r, p, h: (r, -p)),
    ("sinal do roll invertido (roll = sul)", lambda r, p, h: (-r, p)),
    ("referencial do corpo (roll = frente e pitch = direita)", lambda r, p, h: body_to_ned(r, p, h)),
    ("referencial do corpo (pitch = frente e roll = direita)", lambda r, p, h: body_to_ned(p, r, h)),
]


def angle_between(a, b):
    return abs(math.degrees(math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])))


def check_axes(bridge, cfg, args):
    confirm_flight("O drone vai decolar até uns 1,2 m e, um movimento de cada vez, andar uns 0,4 m para a frente, "
                   "0,4 m para a esquerda e subir 0,4 m, parando entre eles.")
    flight = FlightTest(bridge, cfg)
    flight.drone.start_takeoff()
    yaw0 = flight.drone.yaw0
    moves = []
    try:
        for name, direction in (("para a frente", (1.0, 0.0, 0.0)), ("para a esquerda", (0.0, 1.0, 0.0)),
                                ("para cima", (0.0, 0.0, 1.0))):
            flight.hold_still(2.0)
            before = flight.drone.latest
            print(f"Agora o drone deve ir {name}...")
            velocity = tuple(AXIS_SPEED_M_S * d for d in direction)
            for _ in range(round(AXIS_TIME_S / flight.dt)):
                flight.tick(velocity)
            flight.hold_still(2.0)
            moves.append((name, velocity, before, flight.drone.latest))
    except TestStopped as reason:
        print(f"Teste interrompido: {reason}")
    flight.land()

    print(f"\nRumo do drone no zero: {yaw0:.1f} graus")
    horizontal = []
    for name, (vx, vy, vz), before, after in moves:
        d_north = after["north_m"] - before["north_m"]
        d_east = after["east_m"] - before["east_m"]
        d_up = DjiDrone.height(after) - DjiDrone.height(before)
        forward, left = ned_to_local(d_north, d_east, yaw0)
        print(f"{name}: andou {forward:+.2f} m para a frente, {left:+.2f} m para a esquerda, {d_up:+.2f} m para cima")
        if name == "para cima":
            if d_up >= 0.2:
                print("  vertical OK")
            elif d_up <= -0.2:
                print("  VERTICAL INVERTIDO: o throttle positivo fez o drone descer")
            else:
                print("  o drone quase não subiu: o virtual stick pode não estar valendo (veja Autoridade no app)")
            continue
        stick = stick_from_ned(*local_to_ned(vx, vy, yaw0), vz)
        horizontal.append((stick["roll"], stick["pitch"], after.get("yaw_deg", yaw0), (d_north, d_east)))

    if len(horizontal) < 2:
        print("Faltaram movimentos horizontais para concluir sobre os eixos.")
        return
    if any(math.hypot(*measured) < MIN_DISPLACEMENT_M for *_, measured in horizontal):
        print("O drone quase não se mexeu na horizontal: o virtual stick pode não estar valendo (veja Autoridade).")
        return
    scores = []
    for label, predict in AXIS_HYPOTHESES:
        worst = max(angle_between(predict(r, p, h), measured) for r, p, h, measured in horizontal)
        scores.append((worst, label))
    matching = [label for worst, label in scores if worst <= MAX_DIRECTION_ERROR_DEG]
    best_error, best_label = min(scores)
    if AXIS_HYPOTHESES[0][0] in matching:
        print(f"\nEIXOS OK: o drone andou na direção pedida (erro de direção de até {scores[0][0]:.0f} graus).")
        if len(matching) > 1:
            print("Com este rumo o teste não separa a leitura que o app supõe de " + " ou de ".join(matching[1:])
                  + ". Repita com o drone virado uns 90 graus para outro lado antes de voar a missão.")
    elif matching:
        print(f"\nEIXOS ERRADOS: o drone se comporta como '{matching[0]}'. Corrija stick_from_ned em ponte.py e "
              "repita este teste antes da missão.")
    else:
        print(f"\nA direção não bate com nenhuma leitura conhecida (a mais próxima, '{best_label}', erra "
              f"{best_error:.0f} graus). Não voe a missão: veja os deslocamentos acima.")


def hover(bridge, cfg, args):
    target = (0.0, 0.0, cfg.altitude_m)
    confirm_flight(f"O drone vai decolar e pairar {args.segundos:.0f} s a {cfg.altitude_m:.2f} m, em cima do "
                   "ponto de decolagem.")
    environment = bridge.environment()
    flight = FlightTest(bridge, cfg)
    flight.drone.start_takeoff()
    rows = []
    try:
        print("Subindo até a altura do quadrado...")
        flight.go_to(target, limit_s=20.0)
        print(f"Pairando {args.segundos:.0f} s...")
        for i in range(round(args.segundos / flight.dt)):
            position, velocity = flight.tick(flight.controller(target))
            t = flight.drone.latest
            rows.append({
                "environment": environment,
                "sim_time_s": round((i + 1) * flight.dt, 2),
                "x_m": round(position[0], 3), "y_m": round(position[1], 3), "z_m": round(position[2], 3),
                "vx_m_s": round(velocity[0], 3), "vy_m_s": round(velocity[1], 3), "vz_m_s": round(velocity[2], 3),
                "alt_m": t.get("alt_m"), "tof_m": t.get("tof_m"),
                "inside_t01": within_tolerance(cfg, target, position, velocity),
            })
    except TestStopped as reason:
        print(f"Teste interrompido: {reason}")
    touchdown = flight.land()
    if not rows:
        return

    Path(args.saida).parent.mkdir(parents=True, exist_ok=True)
    with open(args.saida, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    longest = run = 0
    for row in rows:
        run = run + 1 if row["inside_t01"] else 0
        longest = max(longest, run)
    z = [row["z_m"] for row in rows]
    vz = [row["vz_m_s"] for row in rows]
    drift = max(math.hypot(row["x_m"], row["y_m"]) for row in rows)
    print(f"\n{len(rows) * flight.dt:.0f} s pairando, log em {args.saida}")
    print(f"  altura: média {statistics.fmean(z):.3f} m, desvio {statistics.pstdev(z):.3f} m")
    for key in ("alt_m", "tof_m"):
        values = [row[key] for row in rows if row[key] is not None]
        if values:
            print(f"  {key}: desvio {statistics.pstdev(values):.3f} m em {len(values)} leituras")
    print(f"  velocidade vertical: desvio {statistics.pstdev(vz):.3f} m/s")
    print(f"  maior distância do ponto A na horizontal: {drift:.2f} m")
    print(f"  dentro do T01: {sum(row['inside_t01'] for row in rows) / len(rows):.0%} do tempo, maior trecho "
          f"seguido {longest * flight.dt:.1f} s (o T01 pede {cfg.hold_s:.0f} s)")
    if statistics.pstdev(vz) > VZ_NOISE_LIMIT_M_S:
        print("  O ruído da velocidade vertical passa de 2 cm/s: pelo estudo do README, filtrar a leitura antes "
              "de comparar com o T01.")
    if touchdown is not None:
        verdict = "dentro" if touchdown <= cfg.touchdown_speed_limit_m_s else "FORA"
        print(f"  toque a {touchdown:.2f} m/s, {verdict} do limite de {cfg.touchdown_speed_limit_m_s} m/s do T01")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_bridge_arguments(parser)
    parser.add_argument("--config", help="o mesmo JSON da missão (altura, limites de velocidade e tolerâncias)")
    tests = parser.add_subparsers(dest="teste", required=True)
    p = tests.add_parser("ler", help="telemetria por alguns segundos, com o drone no chão")
    p.add_argument("--segundos", type=float, default=10.0)
    p.set_defaults(run=read_telemetry)
    p = tests.add_parser("foto", help="salva um quadro da câmera")
    p.add_argument("--saida", default="foto.jpg")
    p.set_defaults(run=save_frame)
    p = tests.add_parser("eixos", help="decola e confere a direção de cada eixo do virtual stick")
    p.set_defaults(run=check_axes)
    p = tests.add_parser("pairar", help="decola, paira na altura do quadrado e mede o quanto a leitura oscila")
    p.add_argument("--segundos", type=float, default=60.0)
    p.add_argument("--saida", default="voos/pairar.csv")
    p.set_defaults(run=hover)
    args = parser.parse_args()

    cfg = load_config(args.config)
    try:
        bridge = open_bridge(args)
    except BridgeError as error:
        raise SystemExit(f"Erro: {error}")
    except KeyboardInterrupt:
        raise SystemExit("Cancelado antes de conectar.")
    try:
        args.run(bridge, cfg, args)
    except KeyboardInterrupt:
        print("\nInterrompido.")
        bridge.release()
    except MissionAborted as error:
        print(f"Teste abortado: {error}")
    except BridgeError as error:
        print(f"Erro na ponte: {error}")
    finally:
        bridge.close()


if __name__ == "__main__":
    main()
