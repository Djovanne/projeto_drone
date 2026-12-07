"""App falso da ponte, para testar a parte Python sem celular e sem drone.

Voa um ponto material como o do simulador, em tempo real, com o drone apontado para um rumo diferente de zero, para
exercitar a conversão entre o referencial da missão e norte/leste. Fala um dos dois protocolos:

- djibridge (padrão): o do app br.usp.poli.psi3442.djibridge, descrito em ponte_djibridge.py. Como o app de verdade,
  ele conecta no notebook, manda telemetria a cada 50 ms e quadros da câmera sozinho, não limita a velocidade e
  religa o virtual stick a cada comando de velocidade. Se o notebook cair, ele tenta de novo a cada segundo.
- ponte: o do app reserva ponte-dji-g08, que espera o notebook conectar na porta 8765.

Ele lê pitch e roll do jeito que ponte.py supõe, então não confere os eixos: isso só o teste de eixos no drone de
verdade faz. Com --eixos trocados ele lê ao contrário, para ver o que esse teste mostra quando os eixos estão
errados.

    python app_falso.py                         e em outro terminal   python teste_ponte.py ler
    python app_falso.py --protocolo ponte       e em outro terminal   python teste_ponte.py --app ponte --ip 127.0.0.1 ler
"""

import argparse
import io
import json
import math
import random
import socket
import struct
import threading
import time
from collections import deque

PORT = 8765
TICK_S = 0.02
TELEMETRY_S = 0.1

# djibridge protocol, as in ponte_djibridge.py.
DJIBRIDGE_PORT = 5000
DJIBRIDGE_HEADER = struct.Struct(">2sBIH")
DJIBRIDGE_TELEMETRY_S = 0.05
DJIBRIDGE_FRAME_S = 0.2
DJIBRIDGE_WATCHDOG_S = 0.5

# Same limits and watchdog as DroneLink.kt.
MAX_HORIZONTAL_M_S = 0.5
MAX_VERTICAL_M_S = 0.4
MAX_YAW_DEG_S = 30.0
CEILING_M = 2.5
HOVER_AFTER_S = 0.5
RELEASE_AFTER_S = 3.0

# Point mass like SimulatedDrone, plus the SDK's own takeoff and landing.
LATENCY_S = 0.12
HORIZONTAL_ACCEL_M_S2 = 0.8
VERTICAL_ACCEL_M_S2 = 0.6
TAKEOFF_HEIGHT_M = 1.2
TAKEOFF_SPEED_M_S = 0.6
LANDING_SPEED_M_S = 0.6
LANDING_SLOW_BELOW_M = 0.5
LANDING_SLOW_SPEED_M_S = 0.3


def clamp(value, limit):
    return max(-limit, min(limit, value))


def move_toward(current, desired, max_change):
    return current + clamp(desired - current, max_change)


class FakeDrone:
    """Drone state, changed by the physics thread and by the commands. One lock guards all of it."""

    def __init__(self, heading_deg, swapped_axes, noise, seed):
        self.lock = threading.Lock()
        self.heading_deg = heading_deg
        self.swapped_axes = swapped_axes
        self.noise = noise
        self.rng = random.Random(seed)
        self.pos = [0.0, 0.0, 0.0]  # north, east, up
        self.vel = [0.0, 0.0, 0.0]
        self.pending = deque([(0.0, 0.0, 0.0)] * round(LATENCY_S / TICK_S))
        self.odometry = [0.0, 0.0]
        self.flying = False
        self.mode = "ground"  # ground, takeoff, hover or landing
        self.stick_active = False
        self.hovering = False
        self.stick = (0.0, 0.0, 0.0, 0.0)  # pitch, roll, throttle, yaw
        self.last_stick = 0.0
        self.authority_reason = ""
        self.battery = 80.0

    def takeoff(self):
        with self.lock:
            if self.flying:
                return "o drone já está voando"
            self.flying = True
            self.mode = "takeoff"
        print("app falso: decolando")
        return None

    def land(self):
        with self.lock:
            self.stick_active = False
            if not self.flying:
                return "o drone não está voando"
            self.mode = "landing"
        print("app falso: pousando")
        return None

    def enable_stick(self):
        with self.lock:
            self.stick_active = True
            self.stick = (0.0, 0.0, 0.0, 0.0)
            self.last_stick = time.monotonic()
            if self.flying:
                self.mode = "hover"
        print("app falso: virtual stick ligado")
        return None

    def disable_stick(self):
        with self.lock:
            self.stick_active = False
            self.authority_reason = "pedido do notebook"
        print("app falso: virtual stick desligado")
        return None

    def zero(self):
        with self.lock:
            self.odometry = [0.0, 0.0]
        return None

    def set_stick(self, pitch, roll, throttle, yaw, limited=True):
        """limited applies the limits of ponte-dji-g08. The djibridge app has none."""
        if limited:
            norm = math.hypot(pitch, roll)
            if norm > MAX_HORIZONTAL_M_S:
                pitch, roll = pitch * MAX_HORIZONTAL_M_S / norm, roll * MAX_HORIZONTAL_M_S / norm
            throttle, yaw = clamp(throttle, MAX_VERTICAL_M_S), clamp(yaw, MAX_YAW_DEG_S)
        with self.lock:
            self.stick = (pitch, roll, throttle, yaw)
            self.last_stick = time.monotonic()

    def state(self):
        """Copy of what the telemetry of either protocol is built from."""
        with self.lock:
            return {"pos": list(self.pos), "vel": list(self.vel), "odometry": list(self.odometry),
                    "flying": self.flying, "mode": self.mode, "stick_active": self.stick_active,
                    "battery": self.battery, "noise": self.rng.gauss(0.0, self.noise) if self.noise else 0.0,
                    "noise_v": [self.rng.gauss(0.0, self.noise) if self.noise else 0.0 for _ in range(3)]}

    def client_lost(self):
        with self.lock:
            self.last_stick = 0.0

    def _desired_velocity(self):
        """North, east and up velocity the drone is trying to reach. Called with the lock held."""
        if self.stick_active:
            age = time.monotonic() - self.last_stick
            if age > RELEASE_AFTER_S:
                self.stick_active = False
                self.authority_reason = "sem comando do notebook"
                print("app falso: virtual stick desligado, sem comando do notebook")
            elif age > HOVER_AFTER_S:
                self.hovering = True
                return 0.0, 0.0, 0.0
            else:
                self.hovering = False
                pitch, roll, throttle, _ = self.stick
                if self.pos[2] >= CEILING_M:
                    throttle = min(throttle, 0.0)
                north, east = (pitch, roll) if self.swapped_axes else (roll, pitch)
                return north, east, throttle
        self.hovering = False
        if self.mode == "takeoff":
            if self.pos[2] < TAKEOFF_HEIGHT_M:
                return 0.0, 0.0, TAKEOFF_SPEED_M_S
            self.mode = "hover"
        elif self.mode == "landing":
            speed = LANDING_SPEED_M_S if self.pos[2] > LANDING_SLOW_BELOW_M else LANDING_SLOW_SPEED_M_S
            return 0.0, 0.0, -speed
        return 0.0, 0.0, 0.0

    def tick(self, dt):
        with self.lock:
            if not self.flying:
                return
            self.pending.append(self._desired_velocity())
            desired = self.pending.popleft()
            accel = (HORIZONTAL_ACCEL_M_S2, HORIZONTAL_ACCEL_M_S2, VERTICAL_ACCEL_M_S2)
            for i in range(3):
                self.vel[i] = move_toward(self.vel[i], desired[i], accel[i] * dt)
                self.pos[i] += self.vel[i] * dt
            self.odometry[0] += self.vel[0] * dt
            self.odometry[1] += self.vel[1] * dt
            self.battery -= dt / 30.0
            if self.pos[2] <= 0.0:
                self.pos[2] = 0.0
                if self.mode == "landing":
                    print(f"app falso: tocou o chão a {abs(self.vel[2]):.2f} m/s")
                    self.vel = [0.0, 0.0, 0.0]
                    self.flying = False
                    self.mode = "ground"
                else:
                    self.vel[2] = max(0.0, self.vel[2])

    def telemetry(self):
        """Same fields as DroneLink.telemetry() in the app."""
        with self.lock:
            def noisy(value):
                return round(value + self.rng.gauss(0.0, self.noise), 3)

            return {
                "type": "telemetry",
                "t": time.monotonic(),
                "registered": True,
                "connected": True,
                "flying": self.flying,
                "motors_on": self.flying,
                "alt_m": noisy(self.pos[2]),
                "tof_m": round(self.pos[2], 1),
                "vn": noisy(self.vel[0]),
                "ve": noisy(self.vel[1]),
                "vd": noisy(-self.vel[2]),
                "yaw_deg": self.heading_deg,
                "pitch_deg": 0.0,
                "roll_deg": 0.0,
                "north_m": round(self.odometry[0], 3),
                "east_m": round(self.odometry[1], 3),
                "battery_pct": int(self.battery),
                "flight_mode": "APP_FALSO",
                "landing_confirmation": False,
                "stick_active": self.stick_active,
                "hovering": self.hovering,
                "vs_enabled": self.stick_active,
                "vs_advanced": self.stick_active,
                "authority": "MSDK" if self.stick_active else "RC",
                "authority_reason": self.authority_reason,
                "stick": list(self.stick),
            }


def physics_loop(drone):
    next_tick = time.monotonic()
    while True:
        drone.tick(TICK_S)
        next_tick += TICK_S
        time.sleep(max(0.0, next_tick - time.monotonic()))


def fake_jpeg():
    """A camera frame for the frame command, drawn with Pillow when it is installed."""
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        return None
    image = Image.new("RGB", (640, 360), (40, 90, 140))
    ImageDraw.Draw(image).text((20, 20), "app falso", fill=(255, 255, 255))
    buffer = io.BytesIO()
    image.save(buffer, "JPEG", quality=70)
    return buffer.getvalue(), 640, 360


class FakeApp:
    """TCP server with BridgeServer.kt's behavior: one notebook at a time, a new connection replaces the old one."""

    def __init__(self, drone, host, port):
        self.drone = drone
        self.server = socket.create_server((host, port))
        self.client = None
        self.write_lock = threading.Lock()

    def run(self):
        threading.Thread(target=physics_loop, args=(self.drone,), daemon=True).start()
        threading.Thread(target=self._telemetry, daemon=True).start()
        while True:
            sock, address = self.server.accept()
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            old, self.client = self.client, sock
            if old is not None:
                old.close()
            print(f"app falso: notebook conectado de {address[0]}")
            threading.Thread(target=self._read, args=(sock,), daemon=True).start()

    def _telemetry(self):
        while True:
            if self.client is not None:
                self._send(self.drone.telemetry())
            time.sleep(TELEMETRY_S)

    def _read(self, sock):
        try:
            self._send({"type": "hello", "app": "ponte-dji-g08", "protocol": 1}, sock)
            for line in sock.makefile("rb"):
                if line.strip():
                    self._handle(line)
        except OSError:
            pass
        finally:
            sock.close()
            if self.client is sock:
                self.client = None
                self.drone.client_lost()
                print("app falso: notebook desconectou")

    def _handle(self, line):
        try:
            message = json.loads(line)
        except ValueError as error:
            self._ack("?", f"linha não é JSON: {error}")
            return
        cmd = message.get("cmd", "")
        if cmd == "stick":
            values = [message.get(key) for key in ("pitch", "roll", "throttle", "yaw")]
            # Like optDouble in the app: anything that is not a finite number counts as 0.
            self.drone.set_stick(*(float(v) if isinstance(v, (int, float)) and math.isfinite(v) else 0.0
                                   for v in values))
            return
        actions = {
            "takeoff": self.drone.takeoff,
            "land": self.drone.land,
            "confirm_landing": lambda: None,
            "vs_on": self.drone.enable_stick,
            "vs_off": self.drone.disable_stick,
            "zero": self.drone.zero,
        }
        if cmd == "frame":
            frame = fake_jpeg()
            if frame is None:
                self._ack("frame", "o app falso precisa do Pillow para gerar o quadro")
                return
            jpeg, width, height = frame
            header = {"type": "frame", "bytes": len(jpeg), "width": width, "height": height, "t": time.monotonic()}
            self._send(header, payload=jpeg)
        elif cmd in actions:
            self._ack(cmd, actions[cmd]())
        else:
            self._ack(cmd, "comando desconhecido")

    def _ack(self, cmd, error):
        self._send({"type": "ack", "cmd": cmd, "ok": error is None, "error": error})

    def _send(self, message, sock=None, payload=b""):
        sock = sock or self.client
        if sock is None:
            return
        data = (json.dumps(message) + "\n").encode("utf-8") + payload
        with self.write_lock:
            try:
                sock.sendall(data)
            except OSError:
                sock.close()


def finite(value):
    """Like optDouble in the app: anything that is not a finite number counts as 0."""
    return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else 0.0


class FakeDjiBridgeApp:
    """TCP client with the djibridge app's behavior. It connects to the notebook and tries again when it drops."""

    def __init__(self, drone, host, port):
        self.drone = drone
        self.host = host
        self.port = port
        self.sock = None
        self.write_lock = threading.Lock()
        self.seq = 0
        self.emergency = False
        self.has_flown = False
        self.last_packet = 0.0
        self.watchdog_tripped = False

    def run(self):
        threading.Thread(target=physics_loop, args=(self.drone,), daemon=True).start()
        threading.Thread(target=self._stream, daemon=True).start()
        while True:
            try:
                sock = socket.create_connection((self.host, self.port), timeout=2.0)
            except OSError:
                time.sleep(1.0)
                continue
            sock.settimeout(None)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print(f"app falso: conectado ao notebook em {self.host}:{self.port}")
            self.last_packet = time.monotonic()
            self.sock = sock
            try:
                self._read(sock)
            except (OSError, ValueError) as error:
                print(f"app falso: a conexão caiu ({error or type(error).__name__}), comando zerado")
            finally:
                self.sock = None
                sock.close()
                self.drone.client_lost()
            time.sleep(1.0)

    def _read(self, sock):
        stream = sock.makefile("rb")
        while True:
            header = stream.read(DJIBRIDGE_HEADER.size)
            if len(header) < DJIBRIDGE_HEADER.size:
                raise ConnectionError("o notebook fechou a conexão")
            magic, kind, length, seq = DJIBRIDGE_HEADER.unpack(header)
            if magic != b"DR":
                raise ValueError(f"cabeçalho {magic!r} em vez de b'DR'")
            payload = stream.read(length)
            if len(payload) < length:
                raise ConnectionError("a conexão caiu no meio de um pacote")
            self.last_packet = time.monotonic()
            if kind == 1:
                self._handle(json.loads(payload), seq)
            elif kind != 4:
                print(f"app falso: tipo de pacote inesperado do notebook: {kind}")

    def _handle(self, message, seq):
        kind = message.get("type", "")
        if kind == "velocity":
            if self.emergency:
                return
            if not self.drone.stick_active:
                self.drone.enable_stick()
            vx, vy, vz, yaw_rate = (finite(message.get(key)) for key in ("vx", "vy", "vz", "yaw_rate"))
            # The app passes vx to setRoll and vy to setPitch, with no limit.
            self.drone.set_stick(vy, vx, vz, math.degrees(yaw_rate), limited=False)
        elif kind == "takeoff":
            self.emergency = False
            self.drone.zero()
            error = self.drone.takeoff()
            self.has_flown = self.has_flown or error is None
            self._ack(kind, seq, error)
        elif kind == "land":
            self._ack(kind, seq, self.drone.land())
        elif kind == "emergency_hover":
            self.emergency = True
            self.drone.set_stick(0.0, 0.0, 0.0, 0.0, limited=False)
            print(f"app falso: emergência ({message.get('reason')}), comando zerado e travado")
            self._ack(kind, seq, None)
        elif kind == "return_to_home":
            self._ack(kind, seq, None, "local_indoor_rth_ready")
        else:
            print(f"app falso: comando desconhecido ignorado: {kind!r}")

    def _ack(self, kind, seq, error, detail="ok"):
        message = {"type": "ack", "command_type": kind, "ok": error is None, "ref_seq": seq,
                   "detail": error or detail, "timestamp": time.time(), "sender": "android"}
        self._send(4, json.dumps(message).encode("utf-8"))

    def telemetry(self):
        """Same fields as the app's TelemetrySnapshot: north, east and up, angles in radians."""
        s = self.drone.state()
        pos, vel, noise = s["pos"], s["vel"], s["noise_v"]
        speed = math.sqrt(sum(v * v for v in vel))
        if self.emergency:
            state = "EMERGENCY"
        elif s["mode"] == "takeoff":
            state = "TAKING_OFF"
        elif s["flying"] and s["mode"] == "landing":
            state = "LANDING"
        elif s["flying"]:
            state = "HOVERING" if speed < 0.05 else "FLYING"
        else:
            state = "LANDED" if self.has_flown else "IDLE"
        return {"type": "telemetry", "timestamp": time.time(), "sender": "android",
                "x": round(s["odometry"][0], 3), "y": round(s["odometry"][1], 3),
                "z": round(max(0.0, pos[2] + s["noise"]), 3),
                "vx": round(vel[0] + noise[0], 3), "vy": round(vel[1] + noise[1], 3),
                "vz": round(vel[2] + noise[2], 3),
                "roll": 0.0, "pitch": 0.0, "yaw": math.radians(self.drone.heading_deg),
                "battery_pct": float(int(s["battery"])), "flight_state": state, "position_valid": True}

    def _stream(self):
        """Telemetry every 50 ms, a camera frame every 0.2 s and the 0.5 s watchdog, while connected."""
        frame = fake_jpeg()
        next_frame = 0.0
        while True:
            time.sleep(DJIBRIDGE_TELEMETRY_S)
            if self.sock is None:
                continue
            now = time.monotonic()
            if now - self.last_packet > DJIBRIDGE_WATCHDOG_S:
                if not self.watchdog_tripped:
                    self.watchdog_tripped = True
                    self.drone.set_stick(0.0, 0.0, 0.0, 0.0, limited=False)
                    print("app falso: watchdog, nada do notebook há 0,5 s, comando zerado")
            elif self.watchdog_tripped:
                self.watchdog_tripped = False
                print("app falso: o notebook voltou a mandar pacotes")
            self._send(2, json.dumps(self.telemetry()).encode("utf-8"))
            if frame is not None and now >= next_frame:
                next_frame = now + DJIBRIDGE_FRAME_S
                self._send(3, struct.pack(">d", time.time()) + frame[0])

    def _send(self, kind, payload):
        sock = self.sock
        if sock is None:
            return
        with self.write_lock:
            self.seq = (self.seq + 1) & 0xFFFF
            try:
                sock.sendall(DJIBRIDGE_HEADER.pack(b"DR", kind, len(payload), self.seq) + payload)
            except OSError:
                pass  # the reader sees the drop and reconnects


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--protocolo", choices=("djibridge", "ponte"), default="djibridge",
                        help="djibridge: conecta no notebook, como o app br.usp.poli.psi3442.djibridge. "
                             "ponte: espera o notebook, como o ponte-dji-g08")
    parser.add_argument("--host", default="127.0.0.1",
                        help="djibridge: endereço do notebook. ponte: endereço em que o app falso escuta")
    parser.add_argument("--porta", type=int, help="padrão: 5000 no djibridge e 8765 no ponte")
    parser.add_argument("--rumo", type=float, default=30.0,
                        help="para onde o drone falso aponta, em graus a partir do norte, no sentido horário")
    parser.add_argument("--eixos", choices=("dji", "trocados"), default="dji",
                        help="como o drone falso lê pitch e roll")
    parser.add_argument("--ruido", type=float, default=0.0,
                        help="desvio padrão do ruído na altura (m) e na velocidade (m/s) lidas")
    parser.add_argument("--semente", type=int, default=1)
    args = parser.parse_args()

    drone = FakeDrone(args.rumo, args.eixos == "trocados", args.ruido, args.semente)
    if args.protocolo == "djibridge":
        port = args.porta or DJIBRIDGE_PORT
        app = FakeDjiBridgeApp(drone, args.host, port)
        where = f"conectando no notebook em {args.host}:{port}"
    else:
        port = args.porta or PORT
        app = FakeApp(drone, args.host, port)
        where = f"esperando o notebook em {args.host}:{port}"
    print(f"app falso ({args.protocolo}) {where}, rumo {args.rumo:.0f} graus, eixos {args.eixos}, "
          f"ruído {args.ruido} (Ctrl+C para sair)")
    try:
        app.run()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
