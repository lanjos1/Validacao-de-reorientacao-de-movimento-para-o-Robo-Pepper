import csv
import math
import signal
import sys
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

CSV_TRAJETORIA = "trajetoria_pepper_v2_alta_res.csv"
CSV_LOG_JS = "joint_states_gazebo.csv"
SAIDA_TABELA_CSV = "tabela_articulacoes_gazebo.csv"

JOINT_ORDER = [
    "LShoulderPitch",
    "LShoulderRoll",
    "LElbowRoll",
    "LElbowYaw",
    "RShoulderPitch",
    "RShoulderRoll",
    "RElbowRoll",
    "RElbowYaw",
    "HeadYaw",
    "HeadPitch",
    "HipRoll",
    "HipPitch",
]

JOINT_META = {
    "LShoulderPitch": ("Articulação do ombro esquerdo frente e trás", "X"),
    "LShoulderRoll": ("Articulação do ombro esquerdo direita e esquerda", "Y"),
    "LElbowRoll": ("Articulação do cotovelo esquerdo flexão e extensão", "Y0"),
    "LElbowYaw": ("Torção da articulação do ombro esquerdo", "Z0"),
    "RShoulderPitch": ("Articulação do ombro direito frente e trás", "X"),
    "RShoulderRoll": ("Articulação do ombro direito direita e esquerda", "Y"),
    "RElbowRoll": ("Articulação do cotovelo direito flexão e extensão", "Y0"),
    "RElbowYaw": ("Torção da articulação do ombro direito", "Z0"),
    "HeadYaw": ("Torção da cabeça", "Y"),
    "HeadPitch": ("Articulação da cabeça frente e trás", "X"),
    "HipRoll": ("Articulação do quadril direita e esquerda", "Z"),
    "HipPitch": ("Articulação do quadril frente e trás", "X"),
}


class JointStatesRecorder(Node):
    def __init__(self):
        super().__init__("pepper_joint_states_recorder")
        self.rows = []
        self.t0 = None
        self.create_subscription(JointState, "/joint_states", self.cb_joint_states, 50)
        self.get_logger().info("Gravando /joint_states... Pressione Ctrl+C ao terminar a movimentação.")

    def cb_joint_states(self, msg: JointState):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = stamp
        t_rel = stamp - self.t0

        for idx, name in enumerate(msg.name):
            if name not in JOINT_META:
                continue
            pos = float(msg.position[idx]) if idx < len(msg.position) else float("nan")
            vel = float(msg.velocity[idx]) if idx < len(msg.velocity) else float("nan")
            self.rows.append(
                {
                    "time_s": t_rel,
                    "joint_name": name,
                    "position": pos,
                    "velocity": vel,
                }
            )


def faixa_csv_trajetoria(caminho_csv: str) -> Dict[str, Tuple[float, float]]:
    series = {j: [] for j in JOINT_ORDER}
    with open(caminho_csv, mode="r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            for j in JOINT_ORDER:
                if j in row and row[j] not in (None, ""):
                    try:
                        val = float(row[j])
                        if math.isfinite(val):
                            series[j].append(val)
                    except ValueError:
                        pass
    faixas = {}
    for j, vals in series.items():
        if vals:
            faixas[j] = (min(vals), max(vals))
        else:
            faixas[j] = (0.0, 0.0)
    return faixas


def vel_max_gazebo_para_junta(log_rows: List[dict], joint: str) -> float:
    amostras = [r for r in log_rows if r["joint_name"] == joint]
    if not amostras:
        return 0.0

    amostras.sort(key=lambda r: r["time_s"])

    vels = [abs(r["velocity"]) for r in amostras if math.isfinite(r["velocity"])]
    if vels and max(vels) > 1e-6:
        return max(vels)

    max_v = 0.0
    for i in range(1, len(amostras)):
        dt = amostras[i]["time_s"] - amostras[i - 1]["time_s"]
        p0 = amostras[i - 1]["position"]
        p1 = amostras[i]["position"]
        if dt > 1e-6 and math.isfinite(p0) and math.isfinite(p1):
            v = abs((p1 - p0) / dt)
            if v > max_v:
                max_v = v
    return max_v


def imprimir_e_salvar_tabela(log_rows: List[dict]):
    faixas = faixa_csv_trajetoria(CSV_TRAJETORIA)
    linhas = []

    for joint in JOINT_ORDER:
        movimento, eixo = JOINT_META[joint]
        vmin, vmax = faixas[joint]
        vel_real = vel_max_gazebo_para_junta(log_rows, joint)
        linhas.append(
            {
                "Articulação": joint,
                "Movimento": movimento,
                "Eixo de Rotação": eixo,
                "Faixa no CSV (rad)": f"{vmin:.4f} a {vmax:.4f}",
                "Vel. Real no Gazebo (rad/s)": f"{vel_real:.3f}",
            }
        )

    with open(SAIDA_TABELA_CSV, mode="w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "Articulação",
                "Movimento",
                "Eixo de Rotação",
                "Faixa no CSV (rad)",
                "Vel. Real no Gazebo (rad/s)",
            ],
        )
        writer.writeheader()
        writer.writerows(linhas)

    print("\n=== TABELA FINAL (CSV + VELOCIDADE REAL GAZEBO) ===")
    headers = [
        "Articulação",
        "Movimento",
        "Eixo de Rotação",
        "Faixa no CSV (rad)",
        "Vel. Real no Gazebo (rad/s)",
    ]
    print("| " + " | ".join(headers) + " |")
    print("|" + "|".join([":---" for _ in headers]) + "|")
    for r in linhas:
        print("| " + " | ".join(r[h] for h in headers) + " |")


def main():
    rclpy.init()
    node = JointStatesRecorder()

    def _shutdown(signum, frame):
        if node.rows:
            with open(CSV_LOG_JS, mode="w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(
                    f, fieldnames=["time_s", "joint_name", "position", "velocity"]
                )
                writer.writeheader()
                writer.writerows(node.rows)
            print(f"\nSalvo '{CSV_LOG_JS}' com {len(node.rows)} amostras.")
            imprimir_e_salvar_tabela(node.rows)
        else:
            print("\nNenhuma mensagem de /joint_states foi recebida.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        _shutdown(None, None)


if __name__ == "__main__":
    main()