"""Notebook side of the bridge to the DJI Mini 4 Pro: the client of the Android app and the drone the mission flies.

The reserve app ponte-dji-g08 (repository ReisHugo123/psi3442-p2-grupo08) listens on TCP port 8765 and both sides send one JSON object per line (message list in the
repository README). Nothing here talks to DJI directly. The app does, and it enforces the speed limits, the ceiling
and the stick watchdog whatever this side sends.

The djibridge app speaks another protocol, and ponte_djibridge.DjiBridgeServer translates it into this one, so DjiDrone
flies with either. open_bridge picks one from the command line.
"""

import ipaddress
import json
import math
import queue
import socket
import threading
import time

from drone_sim import MissionAborted

PORT = 8765
PROTOCOL = 1
APPS = ("djibridge", "ponte")


class BridgeError(Exception):
    """The app refused a command, did not answer it or closed the connection."""


def add_bridge_arguments(parser):
    parser.add_argument("--app", choices=APPS, default="djibridge",
                        help="djibridge: o app br.usp.poli.psi3442.djibridge, que conecta no notebook pela porta 5000 (padrão). "
                             "ponte: o app reserva ponte-dji-g08, em que o notebook conecta pela porta 8765")
    parser.add_argument("--ip", help="só com --app ponte: o endereço do celular, mostrado na tela do app")
    parser.add_argument("--porta", type=int, help="a porta TCP, se não for a padrão do app escolhido")
    parser.add_argument("--espera", type=float, default=120.0,
                        help="só com --app djibridge: quantos segundos esperar o celular conectar")


def open_bridge(args):
    """The connection to the app chosen by add_bridge_arguments. Raises BridgeError if it does not come up."""
    if args.app == "ponte":
        if not args.ip:
            raise BridgeError("com --app ponte, passe --ip com o endereço que aparece na tela do app")
        return Bridge(args.ip, args.porta or PORT)
    # Imported here because ponte_djibridge builds on this module.
    from ponte_djibridge import PORT as DJIBRIDGE_PORT, DjiBridgeServer
    return DjiBridgeServer(args.porta or DJIBRIDGE_PORT, wait_s=args.espera)


def local_to_ned(x, y, yaw0_deg):
    """Mission frame to north and east. x points where the drone faced at takeoff and y to its left.

    yaw0_deg is that heading, clockwise from north as DJI reports it. The matrix is its own inverse, so
    ned_to_local is the same formula.
    """
    c = math.cos(math.radians(yaw0_deg))
    s = math.sin(math.radians(yaw0_deg))
    return x * c + y * s, x * s - y * c


def ned_to_local(north, east, yaw0_deg):
    return local_to_ned(north, east, yaw0_deg)


def stick_from_ned(v_north, v_east, v_up):
    """Ground frame velocity to the virtual stick message.

    In DJI's ground coordinate system with velocity control, pitch is the velocity to the east and roll the
    velocity to the north (VirtualStickFlightControlParam in the DJI Mobile SDK reference). The MSDK v5 pages for
    Android could not be read to confirm it, so `teste_ponte.py eixos` checks it in flight before any mission.
    """
    return {"cmd": "stick", "pitch": v_east, "roll": v_north, "throttle": v_up, "yaw": 0.0}


def confirm_flight(description):
    print(description)
    print("Só continue com a área livre e alguém segurando o controle, pronto para apertar a pausa.")
    if input("Digite DECOLAR para continuar: ").strip().upper() != "DECOLAR":
        raise SystemExit("Cancelado, nenhum comando de voo foi enviado.")


class Bridge:
    """Connection to the app. A background thread keeps the latest telemetry and queues acks and camera frames."""

    # What happens to the drone when the notebook stops commanding, and when the virtual stick goes away.
    link_loss_note = "O app solta o drone e o piloto assume"
    stick_lost_note = "o virtual stick desligou (pausa no controle?). O piloto assume"

    def __init__(self, host, port=PORT, timeout_s=5.0):
        self.closed = None
        self.hello = None
        self._latest = None
        self._acks = queue.Queue()
        self._frames = queue.Queue()
        self._hello_received = threading.Event()
        self._send_lock = threading.Lock()
        try:
            self._sock = socket.create_connection((host, port), timeout=timeout_s)
        except OSError as error:
            raise BridgeError(f"não conectou em {host}:{port} ({error}). O app está aberto e na mesma rede?") from error
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock.settimeout(None)
        self._stream = self._sock.makefile("rb")
        threading.Thread(target=self._read_loop, name="bridge-read", daemon=True).start()
        if not self._hello_received.wait(timeout_s):
            self.close()
            raise BridgeError(f"{host}:{port} aceitou a conexão, mas não respondeu como o app da ponte")
        if self.hello.get("protocol") != PROTOCOL:
            self.close()
            raise BridgeError(f"o app fala o protocolo {self.hello.get('protocol')} e este código o {PROTOCOL}")

    def _read_loop(self):
        try:
            while True:
                line = self._stream.readline()
                if not line:
                    raise ConnectionError("o app fechou a conexão")
                message = json.loads(line)
                kind = message.get("type")
                if kind == "telemetry":
                    # One tuple, so readers never see a message paired with another message's arrival time.
                    self._latest = (message, time.monotonic())
                elif kind == "ack":
                    self._acks.put(message)
                elif kind == "frame":
                    jpeg = self._stream.read(message["bytes"])
                    if len(jpeg) != message["bytes"]:
                        raise ConnectionError("a conexão caiu no meio de um quadro da câmera")
                    self._frames.put((message, jpeg))
                elif kind == "hello":
                    self.hello = message
                    self._hello_received.set()
        except (OSError, ValueError, KeyError) as error:
            self.closed = str(error) or type(error).__name__

    def telemetry(self):
        """Latest telemetry message and its age in seconds, or (None, None) before the first one."""
        latest = self._latest
        if latest is None:
            return None, None
        message, received_at = latest
        return message, time.monotonic() - received_at

    def wait_telemetry(self, timeout_s=3.0):
        """The next telemetry message to arrive. The app sends one every 0.1 s."""
        start = time.monotonic()
        while time.monotonic() - start < timeout_s:
            latest = self._latest
            if latest is not None and latest[1] > start:
                return latest[0]
            if self.closed:
                raise BridgeError(f"a conexão com o app caiu: {self.closed}")
            time.sleep(0.02)
        raise BridgeError(f"nenhuma telemetria do app em {timeout_s:.0f} s")

    def send(self, message):
        data = (json.dumps(message) + "\n").encode("utf-8")
        with self._send_lock:
            try:
                self._sock.sendall(data)
            except OSError as error:
                self.closed = self.closed or str(error)
                raise BridgeError(f"falha ao enviar para o app: {error}") from error

    def request(self, cmd, timeout_s=5.0):
        """Send a command and wait for its ack. Raises BridgeError if the app refuses it or does not answer."""
        self._drain(self._acks)
        self.send({"cmd": cmd})
        deadline = time.monotonic() + timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise BridgeError(f"o app não respondeu a {cmd} em {timeout_s:.0f} s")
            try:
                ack = self._acks.get(timeout=min(remaining, 0.2))
            except queue.Empty:
                if self.closed:
                    raise BridgeError(f"a conexão com o app caiu: {self.closed}")
                continue
            if ack.get("cmd") == cmd:
                if not ack.get("ok"):
                    raise BridgeError(f"o app recusou {cmd}: {ack.get('error')}")
                return ack

    def frame(self, timeout_s=4.0):
        """One camera frame as (header, JPEG bytes). The app answers within 2 s, with a frame or an error."""
        self._drain(self._frames)
        self._drain(self._acks)
        self.send({"cmd": "frame"})
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                return self._frames.get(timeout=0.1)
            except queue.Empty:
                pass
            try:
                ack = self._acks.get_nowait()
            except queue.Empty:
                ack = None
            if ack is not None and ack.get("cmd") == "frame" and not ack.get("ok"):
                raise BridgeError(f"sem quadro da câmera: {ack.get('error')}")
            if self.closed:
                raise BridgeError(f"a conexão com o app caiu: {self.closed}")
        raise BridgeError(f"o app não mandou o quadro em {timeout_s:.0f} s")

    def release(self):
        """Virtual stick off, so the RC flies the drone again. Closing the connection does the same in the app."""
        try:
            self.request("vs_off", timeout_s=2.0)
            print("Virtual stick desligado: o drone paira e o controle está com o piloto.")
        except BridgeError as error:
            print(f"Não consegui desligar o virtual stick ({error}). Ao fechar a conexão o app solta o drone.")

    def environment(self):
        """Label for the logs. app_falso.py talks over loopback, and its runs must never pass for real flights."""
        try:
            peer = self._sock.getpeername()[0]
        except OSError as error:
            raise BridgeError(f"a conexão com o app caiu ({error})") from error
        return "fake app, no aircraft" if ipaddress.ip_address(peer).is_loopback else "real flight"

    def close(self):
        try:
            self._sock.close()
        except OSError:
            pass

    @staticmethod
    def _drain(q):
        while True:
            try:
                q.get_nowait()
            except queue.Empty:
                return


class DjiDrone:
    """The real drone, behind the app, with the methods the mission calls on SimulatedDrone."""

    MIN_BATTERY_TAKEOFF_PCT = 40
    MIN_BATTERY_FLIGHT_PCT = 20
    STALE_TELEMETRY_S = 1.0
    LINK_LOST_S = 3.0
    TAKEOFF_TIMEOUT_S = 30.0
    STABLE_HOVER_S = 1.0
    TOUCHDOWN_ZONE_M = 0.3
    MAX_GROUND_HEIGHT_M = 1.0

    def __init__(self, bridge, cfg):
        self.bridge = bridge
        self.cfg = cfg
        self.yaw0 = None
        self.t0 = None
        self.latest = None
        self.latest_age = None
        self.stick_on = False
        self.landing = False
        self.warned_confirmation = False
        self.position = (0.0, 0.0, 0.0)
        self.velocity = (0.0, 0.0, 0.0)
        self.touchdown_vz = None

    @staticmethod
    def height(t):
        """Height above the takeoff point. The altitude the flight controller fuses comes first and the downward
        sensor, in 0.1 m steps, is the fallback."""
        if t.get("alt_m") is not None:
            return t["alt_m"]
        return t.get("tof_m")

    def start_takeoff(self):
        """Pre-flight checks, odometry zeroed on the ground, SDK takeoff, then virtual stick once it hovers."""
        try:
            t = self.bridge.wait_telemetry()
        except BridgeError as error:
            raise MissionAborted(str(error)) from error
        if not t.get("connected"):
            raise MissionAborted("o app não vê o drone. Confira o drone ligado e o cabo do controle no celular")
        if t.get("flying"):
            raise MissionAborted("o drone já está voando. Pouse pelo controle antes de começar")
        battery = t.get("battery_pct")
        if battery is None or battery < self.MIN_BATTERY_TAKEOFF_PCT:
            raise MissionAborted(f"bateria em {battery} %, o mínimo para decolar é {self.MIN_BATTERY_TAKEOFF_PCT} %")
        ground_height = self.height(t)
        if ground_height is None or t.get("yaw_deg") is None or t.get("vn") is None:
            raise MissionAborted("a telemetria ainda não tem altura, rumo ou velocidade")
        if abs(ground_height) > self.MAX_GROUND_HEIGHT_M:
            raise MissionAborted(f"a altura lida no chão é {ground_height:.2f} m. A missão precisa da altura a partir "
                                 "do ponto de decolagem, e esta não é")

        try:
            # Zeroed on the ground, so the origin of the square is the takeoff point, as P02 places A.
            self.bridge.request("zero")
            self.yaw0 = self.bridge.wait_telemetry()["yaw_deg"]
        except BridgeError as error:
            raise MissionAborted(str(error)) from error

        try:
            self.bridge.request("takeoff", timeout_s=20.0)
            self._wait_stable_hover()
            self.bridge.request("vs_on")
            self._wait_for(lambda m: m.get("stick_active"), 3.0, "o virtual stick não ligou")
        except (BridgeError, MissionAborted) as error:
            self._try_landing()
            raise MissionAborted(f"{error}. Pouso automático pedido, fique pronto no controle") from error
        self.stick_on = True
        self.t0 = time.monotonic()
        self._update(*self.bridge.telemetry())

    def _wait_stable_hover(self):
        """The SDK takeoff ends hovering near 1.2 m. Wait until the drone is up there and still."""
        deadline = time.monotonic() + self.TAKEOFF_TIMEOUT_S
        still_since = None
        while time.monotonic() < deadline:
            t = self.bridge.wait_telemetry()
            h = self.height(t)
            still = (t.get("flying") and h is not None and h >= 0.8
                     and t.get("vd") is not None and abs(t["vd"]) <= 0.15)
            if not still:
                still_since = None
            elif still_since is None:
                still_since = time.monotonic()
            elif time.monotonic() - still_since >= self.STABLE_HOVER_S:
                return
        raise MissionAborted(f"a decolagem não estabilizou em {self.TAKEOFF_TIMEOUT_S:.0f} s")

    def _wait_for(self, condition, timeout_s, failure):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if condition(self.bridge.wait_telemetry()):
                return
        raise MissionAborted(failure)

    def _try_landing(self):
        self.stick_on = False
        self.landing = True
        try:
            self.bridge.request("land", timeout_s=10.0)
        except BridgeError:
            pass

    def command(self, velocity):
        """Velocity in the mission frame, sent as a virtual stick message. Ignored once the landing has started."""
        if not self.stick_on:
            return
        vx, vy, vz = (v if math.isfinite(v) else 0.0 for v in velocity)
        north, east = local_to_ned(vx, vy, self.yaw0)
        try:
            self.bridge.send(stick_from_ned(north, east, vz))
        except BridgeError as error:
            raise MissionAborted(f"{error}. {self.bridge.link_loss_note}") from error

    def step(self, sim_time):
        """Keep the mission loop on real time and take the latest telemetry."""
        delay = self.t0 + sim_time - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elif delay < -0.5:
            # Running late: drop the backlog instead of sending a burst of commands.
            self.t0 -= delay
        if self.bridge.closed:
            raise MissionAborted(f"a conexão com o app caiu ({self.bridge.closed}). {self.bridge.link_loss_note}")
        t, age = self.bridge.telemetry()
        if age is None or age > self.LINK_LOST_S:
            raise MissionAborted(f"sem telemetria há {age or 0:.1f} s. {self.bridge.link_loss_note}")
        if self.stick_on and not t.get("stick_active"):
            raise MissionAborted(self.bridge.stick_lost_note)
        if self.landing and t.get("landing_confirmation") and not self.warned_confirmation:
            print("O pouso parou perto do chão e pede confirmação: puxe a alavanca de altura para baixo no controle.")
            self.warned_confirmation = True
        self._update(t, age)

    def _update(self, t, age):
        self.latest, self.latest_age = t, age
        north, east, height = t.get("north_m"), t.get("east_m"), self.height(t)
        vn, ve, vd = t.get("vn"), t.get("ve"), t.get("vd")
        # A missing value keeps the previous reading. problem() reports it and the mission lands.
        if None not in (north, east, height):
            x, y = ned_to_local(north, east, self.yaw0)
            self.position = (x, y, height)
        if None not in (vn, ve, vd):
            vx, vy = ned_to_local(vn, ve, self.yaw0)
            self.velocity = (vx, vy, -vd)
            if self.landing and height is not None and height < self.TOUCHDOWN_ZONE_M:
                self.touchdown_vz = max(self.touchdown_vz or 0.0, abs(vd))

    def read(self):
        return self.position, self.velocity

    def reference_position(self):
        """There is no ground truth in flight, so the summary errors are measured from the drone's own estimate."""
        return self.position

    def problem(self):
        t = self.latest
        if self.latest_age > self.STALE_TELEMETRY_S:
            return f"Telemetry {self.latest_age:.1f} s old"
        if not t.get("connected"):
            return "Drone not connected to the app"
        missing = [key for key in ("north_m", "east_m", "vn", "ve", "vd") if t.get(key) is None]
        if self.height(t) is None:
            missing.append("height")
        if missing:
            return "Telemetry missing " + ", ".join(missing)
        battery = t.get("battery_pct")
        if battery is not None and battery < self.MIN_BATTERY_FLIGHT_PCT:
            return f"Battery at {battery} %"
        return None

    def start_landing(self):
        """SDK automatic landing where the drone is. The app turns the virtual stick off before it."""
        self.stick_on = False
        self.landing = True
        try:
            self.bridge.request("land", timeout_s=10.0)
        except BridgeError as error:
            raise MissionAborted(f"o pouso automático não começou ({error}). O piloto pousa pelo controle") from error

    def landed(self, z, vz):
        return self.landing and self.latest.get("flying") is False

    def touchdown_speed(self):
        """Largest vertical speed in the last 0.3 m of the landing. The drone only reports it is no longer flying
        when the motors stop, already on the floor, so the speed at that moment would be zero."""
        return self.touchdown_vz
