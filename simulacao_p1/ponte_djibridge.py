"""Notebook side of the bridge for the djibridge Android app (package br.usp.poli.psi3442.djibridge).

In this app the phone is the TCP client: the notebook listens on port 5000 and the phone connects to it, with the
notebook's address typed in the app. Each message is a 9-byte big-endian header followed by the payload:

    'D' 'R' | type (uint8) | payload length (uint32) | sequence number (uint16)

Types: 1 command (JSON, notebook to app), 2 telemetry (JSON, every 50 ms), 3 camera frame (float64 Unix time, then a
640x360 JPEG, at most one every 100 ms) and 4 ack or heartbeat (JSON, both ways). Layout, keys and timings were
read from the app's APK of 06/12/2026 (versionName 1.0) and must be checked against its source code.

DjiBridgeServer has the methods of ponte.Bridge and translates this protocol into that one, so DjiDrone,
teste_ponte.py and voo_real.py run unchanged with either app. Where this app behaves differently from ponte-dji-g08:

- It does not limit speed. The limits of ponte-dji-g08 are applied here, before a command leaves the notebook.
- Its watchdog stops the drone when no packet of any kind arrives for 0.5 s. Heartbeats keep it quiet while the
  mission is not commanding, and this side sends zero velocity itself if the mission stops commanding mid-flight.
- It does not report the virtual stick state, and it turns the virtual stick back on at every velocity command. So
  the pause button on the remote only hands the drone to the pilot after the notebook stops sending or after an
  emergency_hover, which is what release() sends.
"""

import json
import math
import queue
import socket
import struct
import threading
import time

from ponte import Bridge, BridgeError

PORT = 5000
HEADER = struct.Struct(">2sBIH")
MAGIC = b"DR"
MSG_COMMAND = 1
MSG_TELEMETRY = 2
MSG_FRAME = 3
MSG_ACK_OR_HEARTBEAT = 4
MAX_PAYLOAD = 10 * 1024 * 1024
FRAME_TIME = struct.Struct(">d")

# The limits DroneLink.kt enforces in ponte-dji-g08. This app sends whatever arrives, so they live here.
MAX_HORIZONTAL_M_S = 0.5
MAX_VERTICAL_M_S = 0.4
MAX_YAW_DEG_S = 30.0
CEILING_M = 2.5

KEEPALIVE_PERIOD_S = 0.1
HEARTBEAT_AFTER_S = 0.2  # the app's watchdog fires after 0.5 s without any packet
HOVER_AFTER_S = 0.5  # the mission stopped commanding: zero velocity, as ponte-dji-g08 does
RELEASE_AFTER_S = 3.0  # still nothing: emergency_hover, after which the pause button gives the pilot the drone

# The app only logs these two. The SDK takeoff stops near 1.2 m and the SDK landing keeps its own speed.
TAKEOFF_TARGET_M = 1.2
LANDING_MAX_VZ_M_S = 0.5

FLYING_STATES = {"TAKING_OFF", "FLYING", "HOVERING", "LANDING"}
GROUND_STATES = {"IDLE", "LANDED"}
ZERO_VELOCITY = {"type": "velocity", "vx": 0.0, "vy": 0.0, "vz": 0.0, "yaw_rate": 0.0}


def clamp(value, limit):
    return max(-limit, min(limit, value))


def finite(value):
    return float(value) if isinstance(value, (int, float)) and math.isfinite(value) else 0.0


def jpeg_size(jpeg):
    """Width and height from the JPEG's start-of-frame marker, or (None, None)."""
    i = 2
    while i + 9 < len(jpeg):
        if jpeg[i] != 0xFF:
            return None, None
        marker = jpeg[i + 1]
        if marker in (0xC0, 0xC1, 0xC2):
            height, width = struct.unpack_from(">HH", jpeg, i + 5)
            return width, height
        i += 2 + struct.unpack_from(">H", jpeg, i + 2)[0]
    return None, None


def translate_telemetry(raw):
    """The app's telemetry with the field names of ponte-dji-g08, which DjiDrone and the tests read.

    x, y and z are north, east and up. The app integrates x and y from the velocity since the last takeoff
    command, and vz is positive up. Before the app has velocity and altitude it sends zeros with position_valid
    false, and those become None, which is how ponte-dji-g08 reports a missing value.
    """
    valid = bool(raw.get("position_valid"))
    state = raw.get("flight_state")

    def reading(key):
        value = raw.get(key)
        return float(value) if valid and isinstance(value, (int, float)) and math.isfinite(value) else None

    def degrees(key):
        value = raw.get(key)
        return math.degrees(value) if isinstance(value, (int, float)) and math.isfinite(value) else None

    vz = reading("vz")
    height = reading("z")
    battery = raw.get("battery_pct")
    if state in FLYING_STATES or state in GROUND_STATES:
        flying = state in FLYING_STATES
    else:
        # EMERGENCY says nothing about where the drone is, so the height decides.
        flying = height > 0.2 if height is not None else None
    return {
        "type": "telemetry",
        "t": raw.get("timestamp"),
        "registered": None,
        "connected": valid,
        "flying": flying,
        "motors_on": None,
        "alt_m": height,
        "tof_m": None,
        "vn": reading("vx"),
        "ve": reading("vy"),
        "vd": 0.0 - vz if vz is not None else None,
        "yaw_deg": degrees("yaw"),
        "pitch_deg": degrees("pitch"),
        "roll_deg": degrees("roll"),
        "north_m": reading("x"),
        "east_m": reading("y"),
        "battery_pct": battery if isinstance(battery, (int, float)) and battery > 0 else None,
        "flight_mode": state,
        "landing_confirmation": None,
        # The app does not report the virtual stick. While flying it accepts velocity commands until an
        # emergency, so that is what True and False mean here.
        "stick_active": False if state == "EMERGENCY" else True if state in FLYING_STATES else None,
        "authority": None,
        "authority_reason": None,
    }


def local_addresses():
    """IPv4 addresses of this computer, to type in the app."""
    try:
        infos = socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
    except OSError:
        return []
    return sorted({info[4][0] for info in infos if not info[4][0].startswith("127.")})


class DjiBridgeServer(Bridge):
    """Waits for the djibridge app to connect and talks to it with the methods of ponte.Bridge."""

    link_loss_note = "O app zera o comando e o drone paira: aperte a pausa no controle para o piloto assumir"
    stick_lost_note = ("o app parou de aceitar comandos (emergência no celular ou no notebook). Aperte a pausa no "
                       "controle para o piloto assumir")

    def __init__(self, port=PORT, wait_s=120.0):
        self.closed = None
        self._latest = None
        self._frame = None
        self._acks = queue.Queue()
        self._send_lock = threading.Lock()
        # Held while deciding on _stick_on and sending, so no zero velocity from the keepalive thread can reach
        # the app after a land command. A velocity command turns the virtual stick back on in the middle of the
        # SDK landing.
        self._stick_lock = threading.Lock()
        self._seq = 0
        self._last_sent = 0.0
        self._stick_on = False
        self._last_stick = 0.0

        try:
            server = socket.create_server(("", port))
        except OSError as error:
            raise BridgeError(f"não consegui abrir a porta {port} no notebook ({error})") from error
        server.settimeout(wait_s)
        addresses = ", ".join(local_addresses()) or "veja com ipconfig"
        print(f"Esperando o app djibridge na porta {port}. No app, ponha o IP do notebook ({addresses}) e a "
              f"porta {port}, e conecte.")
        try:
            self._sock, address = server.accept()
        except socket.timeout as error:
            raise BridgeError(f"o celular não conectou em {wait_s:.0f} s. Mesma rede? O Windows liberou o Python no "
                              "firewall para esta rede?") from error
        finally:
            server.close()
        self._sock.settimeout(None)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.hello = {"app": "djibridge", "celular": address[0]}
        threading.Thread(target=self._read_loop, name="djibridge-read", daemon=True).start()
        threading.Thread(target=self._keepalive, name="djibridge-keepalive", daemon=True).start()

    def _read_exact(self, size):
        data = bytearray()
        while len(data) < size:
            chunk = self._sock.recv(size - len(data))
            if not chunk:
                raise ConnectionError("o app fechou a conexão")
            data += chunk
        return bytes(data)

    def _read_loop(self):
        try:
            while True:
                magic, kind, length, _seq = HEADER.unpack(self._read_exact(HEADER.size))
                if magic != MAGIC:
                    raise ValueError(f"cabeçalho {magic!r} em vez de b'DR': não é o app djibridge")
                if length > MAX_PAYLOAD:
                    raise ValueError(f"pacote de {length} bytes, acima do limite do protocolo")
                payload = self._read_exact(length)
                if kind == MSG_FRAME:
                    (sent_at,) = FRAME_TIME.unpack_from(payload)
                    jpeg = payload[FRAME_TIME.size:]
                    width, height = jpeg_size(jpeg)
                    header = {"type": "frame", "t": sent_at, "bytes": len(jpeg), "width": width, "height": height}
                    self._frame = (header, jpeg, time.monotonic())
                    continue
                message = json.loads(payload)
                if message.get("type") == "telemetry":
                    # One tuple, so readers never see a message paired with another message's arrival time.
                    self._latest = (translate_telemetry(message), time.monotonic())
                elif message.get("type") == "ack":
                    self._acks.put(message)
        except (OSError, ValueError, struct.error) as error:
            self.closed = str(error) or type(error).__name__

    def _write(self, kind, message):
        payload = json.dumps(message).encode("utf-8")
        with self._send_lock:
            self._seq = (self._seq + 1) & 0xFFFF
            seq = self._seq
            try:
                self._sock.sendall(HEADER.pack(MAGIC, kind, len(payload), seq) + payload)
            except OSError as error:
                self.closed = self.closed or str(error)
                raise BridgeError(f"falha ao enviar para o app: {error}") from error
            self._last_sent = time.monotonic()
        return seq

    def send(self, message):
        """The stick message of ponte-dji-g08 as this app's velocity command, inside the limits of ponte-dji-g08.

        roll goes to vx and pitch to vy because the app passes vx to setRoll and vy to setPitch, in the ground
        frame. So both apps hand the same numbers to the SDK, and teste_ponte.py eixos checks both.
        """
        if message.get("cmd") != "stick":
            raise BridgeError(f"{message.get('cmd')} vai por request, não por send")
        north, east, up, yaw = (finite(message.get(key)) for key in ("roll", "pitch", "throttle", "yaw"))
        norm = math.hypot(north, east)
        if norm > MAX_HORIZONTAL_M_S:
            north, east = north * MAX_HORIZONTAL_M_S / norm, east * MAX_HORIZONTAL_M_S / norm
        up = clamp(up, MAX_VERTICAL_M_S)
        latest = self._latest
        if latest is not None and (latest[0].get("alt_m") or 0.0) >= CEILING_M:
            up = min(up, 0.0)
        with self._stick_lock:
            self._last_stick = time.monotonic()
            self._write(MSG_COMMAND, {"type": "velocity", "vx": north, "vy": east, "vz": up,
                                      "yaw_rate": math.radians(clamp(yaw, MAX_YAW_DEG_S))})

    def request(self, cmd, timeout_s=5.0):
        """The commands of ponte-dji-g08 in this app's terms. Raises BridgeError if it refuses or does not answer."""
        if cmd == "zero":
            # The app zeroes x and y on its own when the takeoff command arrives.
            return {"cmd": cmd, "ok": True}
        if cmd == "vs_on":
            # The app turns the virtual stick on at the first velocity command.
            with self._stick_lock:
                self._stick_on = True
                self._last_stick = time.monotonic()
                self._write(MSG_COMMAND, ZERO_VELOCITY)
            return {"cmd": cmd, "ok": True}
        if cmd == "takeoff":
            message = {"type": "takeoff", "target_altitude_m": TAKEOFF_TARGET_M}
        elif cmd == "land":
            message = {"type": "land", "max_vz_mps": LANDING_MAX_VZ_M_S}
        elif cmd == "vs_off":
            message = {"type": "emergency_hover", "reason": "notebook"}
        else:
            raise BridgeError(f"o app djibridge não tem o comando {cmd}")
        self._drain(self._acks)
        with self._stick_lock:
            if cmd != "takeoff":
                self._stick_on = False
            seq = self._write(MSG_COMMAND, message)
        deadline = time.monotonic() + timeout_s
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise BridgeError(f"o app não respondeu a {message['type']} em {timeout_s:.0f} s")
            try:
                ack = self._acks.get(timeout=min(remaining, 0.2))
            except queue.Empty:
                if self.closed:
                    raise BridgeError(f"a conexão com o app caiu: {self.closed}")
                continue
            if ack.get("ref_seq") == seq:
                if not ack.get("ok"):
                    raise BridgeError(f"o app recusou {message['type']}: {ack.get('detail')}")
                return {"cmd": cmd, "ok": True, "detail": ack.get("detail")}

    def frame(self, timeout_s=4.0):
        """The next frame the app streams. It sends them on its own while its camera is on."""
        asked = time.monotonic()
        deadline = asked + timeout_s
        while time.monotonic() < deadline:
            frame = self._frame
            if frame is not None and frame[2] > asked:
                return frame[0], frame[1]
            if self.closed:
                raise BridgeError(f"a conexão com o app caiu: {self.closed}")
            time.sleep(0.05)
        raise BridgeError(f"nenhum quadro da câmera em {timeout_s:.0f} s. A câmera aparece ativa na tela do app?")

    def release(self):
        """Emergency hover in the app: it zeroes the stick and stops taking commands, so the pause button on the
        remote gives the pilot the drone for good."""
        try:
            self.request("vs_off", timeout_s=2.0)
            print("Emergência ligada no app: o drone paira e o app não aceita mais comandos. Aperte a pausa no "
                  "controle para o piloto assumir.")
        except BridgeError as error:
            print(f"Não consegui ligar a emergência no app ({error}). Sem pacotes do notebook o app zera o comando "
                  "e o drone paira. Aperte a pausa no controle.")

    def _keepalive(self):
        while not self.closed:
            time.sleep(KEEPALIVE_PERIOD_S)
            try:
                with self._stick_lock:
                    now = time.monotonic()
                    if self._stick_on and now - self._last_stick > RELEASE_AFTER_S:
                        self._stick_on = False
                        self._write(MSG_COMMAND, {"type": "emergency_hover", "reason": "notebook_sem_comando"})
                        print("A missão parou de comandar há 3 s: emergência ligada no app. Aperte a pausa no "
                              "controle.")
                    elif self._stick_on and now - self._last_stick > HOVER_AFTER_S:
                        self._write(MSG_COMMAND, ZERO_VELOCITY)
                    elif now - self._last_sent > HEARTBEAT_AFTER_S:
                        self._write(MSG_ACK_OR_HEARTBEAT, {"type": "heartbeat", "timestamp": time.time(),
                                                           "sender": "notebook"})
            except BridgeError:
                return
