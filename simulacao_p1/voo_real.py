"""Projeto 1 no drone de verdade: a mesma missão de drone_sim.py, voando pelo app da ponte.

Só depois de `teste_ponte.py eixos` dar EIXOS OK e de `teste_ponte.py pairar` medir o ruído da altura. O drone
decola do ponto A virado para B, e o quadrado vai 1,5 m para a frente e 1,5 m para a esquerda dele, com a margem
de 0,5 m do volume de segurança em volta.

    python voo_real.py                              app djibridge, que conecta no notebook pela porta 5000
    python voo_real.py --app ponte --ip <IP>        o app reserva ponte-dji-g08, com o IP da tela dele
"""

import argparse

from drone_sim import MissionAborted, load_config, run_mission
from ponte import BridgeError, DjiDrone, add_bridge_arguments, confirm_flight, open_bridge


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_bridge_arguments(parser)
    parser.add_argument("--config", help="o mesmo JSON da simulação")
    parser.add_argument("--out", default="voos/voo_real.csv", help="log em CSV, no mesmo formato da simulação")
    args = parser.parse_args()

    cfg = load_config(args.config)
    try:
        bridge = open_bridge(args)
        t = bridge.wait_telemetry()
        environment = bridge.environment()
    except BridgeError as error:
        raise SystemExit(f"Erro: {error}")
    except KeyboardInterrupt:
        raise SystemExit("Cancelado antes de conectar.")
    print(f"Drone conectado: {t.get('connected')}, bateria {t.get('battery_pct')} %, altura lida "
          f"{DjiDrone.height(t)} m, modo {t.get('flight_mode')}, log marcado como '{environment}'")
    try:
        confirm_flight(f"O drone vai decolar e voar o quadrado de {cfg.side_m:.2f} m a {cfg.altitude_m:.2f} m, "
                       f"parando {cfg.hold_s:.0f} s em cada vértice, e pousar em A.")
        run_mission(cfg, DjiDrone(bridge, cfg), args.out, environment, f"real time, {cfg.loop_hz:.0f} Hz loop")
    except MissionAborted as error:
        print(f"A missão não começou: {error}")
    except KeyboardInterrupt:
        print("\nInterrompido.")
        bridge.release()
    finally:
        bridge.close()


if __name__ == "__main__":
    main()
