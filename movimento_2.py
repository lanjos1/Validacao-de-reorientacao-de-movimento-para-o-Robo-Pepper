import argparse
import csv
import threading
from typing import Dict, List, Optional
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


GRUPOS_JUNTA: Dict[str, List[str]] = {
    "braco_direito": [
        "RShoulderPitch",
        "RShoulderRoll",
        "RElbowYaw",
        "RElbowRoll",
        "RWristYaw",
    ],
    "braco_esquerdo": [
        "LShoulderPitch",
        "LShoulderRoll",
        "LElbowYaw",
        "LElbowRoll",
        "LWristYaw",
    ],
    "cabeca": ["HeadYaw", "HeadPitch"],
    "tronco": ["HipRoll", "HipPitch"],
}

GRUPOS_TODOS_PADRAO: List[str] = [
    "braco_direito",
    "braco_esquerdo",
    "cabeca",
]

TOPICOS_POR_GRUPO: Dict[str, str] = {
    "braco_direito": "/right_arm_controller/joint_trajectory",
    "braco_esquerdo": "/left_arm_controller/joint_trajectory",
    "cabeca": "/head_controller/joint_trajectory",
    "tronco": "/torso_controller/joint_trajectory",
}

# Pose neutra por junta (rad). Altere aqui caso queira uma pose neutra específica
# diferente de 0.0 para alguma junta.
POSICAO_NEUTRA: Dict[str, float] = {
    "RShoulderPitch": 0.0,
    "RShoulderRoll": 0.0,
    "RElbowYaw": 0.0,
    "RElbowRoll": 0.0,
    "RWristYaw": 0.0,
    "LShoulderPitch": 0.0,
    "LShoulderRoll": 0.0,
    "LElbowYaw": 0.0,
    "LElbowRoll": 0.0,
    "LWristYaw": 0.0,
    "HeadYaw": 0.0,
    "HeadPitch": 0.0,
    "HipRoll": 0.0,
    "HipPitch": 0.0,
}

CSV_PATH = "trajetoria_pepper_v2_alta_res.csv"


def _sec_to_duration(t_sec: float) -> Duration:
    t_clamped = max(0.0, t_sec)
    sec = int(t_clamped)
    nanosec = int((t_clamped - sec) * 1e9)
    return Duration(sec=sec, nanosec=nanosec)


def _duration_to_sec(d: Duration) -> float:
    return float(d.sec) + float(d.nanosec) / 1e9


class PepperPartPlayer(Node):
    def __init__(
        self,
        grupo: str,
        csv_path: str,
        t_start: Optional[float],
        t_end: Optional[float],
        max_pontos: Optional[int],
        retornar_neutro: bool,
        duracao_retorno: float,
        tempo_extra: Optional[float],
        tempo_aproximacao: float,
        node_name: Optional[str] = None,
    ):
        nome_no = node_name or f"pepper_part_player_{grupo}"
        super().__init__(nome_no)
        self.grupo = grupo
        self.csv_path = csv_path
        self.t_start = t_start
        self.t_end = t_end
        self.max_pontos = max_pontos
        self.retornar_neutro = retornar_neutro
        self.duracao_retorno = max(0.2, duracao_retorno)
        self.tempo_aproximacao = max(0.0, tempo_aproximacao)

        if tempo_extra is not None:
            self.tempo_extra = max(0.0, tempo_extra)
        else:
            self.tempo_extra = (self.duracao_retorno + 2.0) if retornar_neutro else 2.5

        self.target_joints = GRUPOS_JUNTA[grupo]
        self.topic_name = TOPICOS_POR_GRUPO[grupo]
        self.current_positions: Dict[str, float] = {}

        self.publisher_ = self.create_publisher(JointTrajectory, self.topic_name, 10)
        self.subscription = self.create_subscription(
            JointState, "/joint_states", self._joint_state_cb, 10
        )
        self.get_logger().info(f"Grupo: '{self.grupo}' -> Tópico: {self.topic_name}")

    def _joint_state_cb(self, msg: JointState):
        for name, pos in zip(msg.name, msg.position):
            if name in self.target_joints:
                self.current_positions[name] = float(pos)

    def _now_sec(self) -> float:
        ns = self.get_clock().now().nanoseconds
        return ns / 1e9

    def load_trajectory_from_csv(self) -> JointTrajectory:
        traj = JointTrajectory()
        traj.joint_names = self.target_joints

        pontos_csv = []
        with open(self.csv_path, mode="r", encoding="utf-8") as f:
            sample = f.read(2048)
            f.seek(0)
            try:
                dialect = csv.Sniffer().sniff(sample, delimiters=",;\t ")
            except csv.Error:
                dialect = csv.excel

            reader = csv.DictReader(f, dialect=dialect)
            reader.fieldnames = [h.strip() for h in (reader.fieldnames or [])]
            time_col = (
                "TimeStamp" if "TimeStamp" in reader.fieldnames else reader.fieldnames[0]
            )

            t0 = None
            last_rel_t = -0.05
            for row in reader:
                if not row or not row.get(time_col):
                    continue

                clean_row = {
                    (k.strip() if k else k): (v.strip() if isinstance(v, str) else v)
                    for k, v in row.items()
                }

                t_val = float(clean_row[time_col])

                if self.t_start is not None and t_val < self.t_start:
                    continue
                if self.t_end is not None and t_val > self.t_end:
                    continue

                if t0 is None:
                    t0 = t_val

                rel_t = t_val - t0
                if rel_t <= last_rel_t:
                    rel_t = last_rel_t + 0.05
                last_rel_t = rel_t

                positions = []
                for j in self.target_joints:
                    val = clean_row.get(j, "")
                    positions.append(float(val) if val not in (None, "") else 0.0)

                pontos_csv.append((rel_t, positions))

                if self.max_pontos is not None and len(pontos_csv) >= self.max_pontos:
                    break

        if not pontos_csv:
            return traj

        offset_t = self.tempo_aproximacao if self.tempo_aproximacao > 0.0 else 0.0
        if offset_t > 0.0:
            primeiras_pos = pontos_csv[0][1]
            pos_iniciais = [
                float(self.current_positions.get(j, primeiras_pos[idx]))
                for idx, j in enumerate(self.target_joints)
            ]
            ponto_inicio = JointTrajectoryPoint()
            ponto_inicio.positions = pos_iniciais
            ponto_inicio.time_from_start = _sec_to_duration(0.0)
            traj.points.append(ponto_inicio)

        for rel_t, positions in pontos_csv:
            point = JointTrajectoryPoint()
            point.positions = positions
            point.time_from_start = _sec_to_duration(rel_t + offset_t)
            traj.points.append(point)

        if self.retornar_neutro and traj.points:
            ultimo_t = _duration_to_sec(traj.points[-1].time_from_start)
            ponto_neutro = JointTrajectoryPoint()
            ponto_neutro.positions = [
                float(POSICAO_NEUTRA.get(j, 0.0)) for j in self.target_joints
            ]
            ponto_neutro.time_from_start = _sec_to_duration(
                ultimo_t + self.duracao_retorno
            )
            traj.points.append(ponto_neutro)

        return traj

    def prepare_trajectory(self) -> Optional[JointTrajectory]:
        while rclpy.ok() and self.publisher_.get_subscription_count() == 0:
            threading.Event().wait(0.2)

        # Aguarda brevemente para receber o estado inicial em /joint_states via executor
        for _ in range(10):
            if not rclpy.ok():
                return None
            threading.Event().wait(0.1)

        traj = self.load_trajectory_from_csv()
        if not traj.points:
            self.get_logger().error("Nenhum ponto encontrado para os filtros informados.")
            return None
        return traj

    def run_with_trajectory(
        self, traj: JointTrajectory, sync_start_time: Optional[float] = None
    ):
        dur_total = _duration_to_sec(traj.points[-1].time_from_start)
        monitor_total = dur_total + self.tempo_extra
        self.get_logger().info(
            f"Enviando {len(traj.points)} pontos para {self.target_joints} "
            f"(duração da trajetória: {dur_total:.2f}s | monitorando até: {monitor_total:.2f}s)..."
        )
        self.publisher_.publish(traj)

        start_sim = sync_start_time if sync_start_time is not None else self._now_sec()
        last_print = -1.0

        while rclpy.ok():
            elapsed = self._now_sec() - start_sim
            if elapsed >= monitor_total:
                break
            if elapsed - last_print >= 0.5 and self.current_positions:
                last_print = elapsed
                status = " | ".join(
                    f"{j}: {self.current_positions.get(j, 0.0):.3f}"
                    for j in self.target_joints
                )
                self.get_logger().info(f"[{elapsed:4.1f}s] {status}")
            threading.Event().wait(0.05)

        self.get_logger().info(f"Execução concluída para '{self.grupo}'.")

    def execute(self):
        self.get_logger().info("Aguardando conexão com o controlador no Gazebo...")
        traj = self.prepare_trajectory()
        if traj is None:
            return
        self.run_with_trajectory(traj)


def resolver_grupos(
    grupo_posicional: Optional[str], grupos_flag: Optional[List[str]]
) -> List[str]:
    escolhas_validas = list(GRUPOS_JUNTA.keys())
    if grupos_flag:
        resultado: List[str] = []
        for item in grupos_flag:
            if item == "todos":
                for g in GRUPOS_TODOS_PADRAO:
                    if g not in resultado:
                        resultado.append(g)
            elif item in escolhas_validas and item not in resultado:
                resultado.append(item)
        return resultado or list(GRUPOS_TODOS_PADRAO)

    if grupo_posicional == "todos":
        return list(GRUPOS_TODOS_PADRAO)
    if grupo_posicional in escolhas_validas:
        return [grupo_posicional]
    return ["braco_direito"]


def parse_args(ros_args=None):
    opcoes_grupo = list(GRUPOS_JUNTA.keys()) + ["todos"]
    parser = argparse.ArgumentParser(
        description="Envia uma ou mais partes do corpo do Pepper para o Gazebo via JointTrajectory."
    )
    parser.add_argument(
        "grupo",
        nargs="?",
        default=None,
        choices=opcoes_grupo,
        help="Parte do corpo a movimentar ou 'todos' para os 3 conjuntos padrão (padrão: braco_direito)",
    )
    parser.add_argument(
        "--grupos",
        nargs="+",
        choices=opcoes_grupo,
        default=None,
        help="Lista de grupos para executar simultaneamente (ex.: --grupos braco_direito braco_esquerdo cabeca)",
    )
    parser.add_argument(
        "--csv",
        default=CSV_PATH,
        help=f"Caminho do arquivo CSV (padrão: {CSV_PATH})",
    )
    parser.add_argument(
        "--t-start",
        type=float,
        default=None,
        help="Tempo inicial (em segundos, coluna TimeStamp) para filtrar o CSV",
    )
    parser.add_argument(
        "--t-end",
        type=float,
        default=None,
        help="Tempo final (em segundos, coluna TimeStamp) para filtrar o CSV",
    )
    parser.add_argument(
        "--max-pontos",
        type=int,
        default=None,
        help="Limita a quantidade de pontos enviados (útil para teste rápido)",
    )
    parser.add_argument(
        "--tempo-aproximacao",
        type=float,
        default=1.0,
        help="Tempo (s) para aproximar suavemente da pose atual até o início do CSV (padrão: 1.0)",
    )
    parser.add_argument(
        "--retornar-neutro",
        "--retornar-zero",
        dest="retornar_neutro",
        action="store_true",
        help="Adiciona um ponto final suave retornando para POSICAO_NEUTRA",
    )
    parser.add_argument(
        "--duracao-retorno",
        type=float,
        default=2.0,
        help="Tempo (em segundos) após o fim da trajetória para retornar à posição neutra (padrão: 2.0)",
    )
    parser.add_argument(
        "--tempo-extra",
        type=float,
        default=None,
        help="Tempo extra em segundos para continuar monitorando após o último ponto",
    )
    args, _ = parser.parse_known_args(ros_args)
    return args


def main(args=None):
    rclpy.init(args=args)
    cli_args = parse_args(args)
    grupos = resolver_grupos(cli_args.grupo, cli_args.grupos)

    nodes: List[PepperPartPlayer] = []
    executor = MultiThreadedExecutor(num_threads=max(2, len(grupos) + 1))

    try:
        for idx, grupo in enumerate(grupos):
            node = PepperPartPlayer(
                grupo=grupo,
                csv_path=cli_args.csv,
                t_start=cli_args.t_start,
                t_end=cli_args.t_end,
                max_pontos=cli_args.max_pontos,
                retornar_neutro=cli_args.retornar_neutro,
                duracao_retorno=cli_args.duracao_retorno,
                tempo_extra=cli_args.tempo_extra,
                tempo_aproximacao=cli_args.tempo_aproximacao,
                node_name=f"pepper_part_player_{grupo}_{idx}",
            )
            nodes.append(node)
            executor.add_node(node)

        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        preparados = []
        for node in nodes:
            node.get_logger().info("Aguardando conexão com o controlador no Gazebo...")
            traj = node.prepare_trajectory()
            if traj is not None:
                preparados.append((node, traj))

        if not preparados:
            return

        t_inicio_comum = preparados[0][0]._now_sec()
        threads = []
        for node, traj in preparados:
            th = threading.Thread(
                target=node.run_with_trajectory,
                args=(traj, t_inicio_comum),
                daemon=True,
            )
            th.start()
            threads.append(th)

        for th in threads:
            th.join()

    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()