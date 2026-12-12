import argparse
import csv
import math
import os
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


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

MARCOS_TEMPO: List[Tuple[float, str]] = [
    (3.25, "P1 (3.25s)"),
    (7.82, "P1→P2 (7.82s)"),
    (12.00, "P2→P3 (12.0s)"),
    (15.98, "P3→P4 (15.98s)"),
    (20.16, "P4→P5 (20.16s)"),
    (21.88, "P5→P6 (21.88s)"),
    (28.31, "P6 fim (28.31s)"),
]

POSES_JANELAS: List[Tuple[str, float, float]] = [
    ("Completa", -1e9, 1e9),
    ("Primeira pose", 3.25, 7.82),
    ("Segunda pose", 7.82, 12.00),
    ("Terceira pose", 12.00, 15.98),
    ("Quarta pose", 15.98, 20.16),
    ("Quinta pose", 20.16, 21.88),
    ("Sexta pose", 21.88, 28.31),
]

CSV_REF_PADRAO = "trajetoria_pepper_v2_alta_res.csv"


def _detect_and_read_csv(path: str) -> Tuple[List[str], List[Dict[str, str]]]:
    with open(path, mode="r", encoding="utf-8") as f:
        sample = f.read(2048)
        f.seek(0)
        try:
            dialect = csv.Sniffer().sniff(sample, delimiters=",;\t ")
        except csv.Error:
            dialect = csv.excel

        reader = csv.DictReader(f, dialect=dialect)
        fieldnames = [h.strip() for h in (reader.fieldnames or [])]
        rows: List[Dict[str, str]] = []
        for raw_row in reader:
            if not raw_row:
                continue
            clean = {
                (k.strip() if k else ""): (v.strip() if isinstance(v, str) else "")
                for k, v in raw_row.items()
            }
            rows.append(clean)
        return fieldnames, rows


def carregar_referencia_csv(
    csv_path: str,
    juntas: List[str],
    tempo_aproximacao: float = 1.0,
    pos_inicial_aprox: Optional[Dict[str, float]] = None,
    retornar_neutro: bool = False,
    duracao_retorno: float = 2.0,
) -> Dict[str, Tuple[List[float], List[float]]]:
    fieldnames, rows = _detect_and_read_csv(csv_path)
    if not fieldnames or not rows:
        raise ValueError(f"CSV vazio ou sem cabeçalho: {csv_path}")

    time_col = "TimeStamp" if "TimeStamp" in fieldnames else fieldnames[0]
    tempos_csv: List[float] = []
    series_csv: Dict[str, List[float]] = {j: [] for j in juntas}

    t0: Optional[float] = None
    last_t = -0.05

    for row in rows:
        t_str = row.get(time_col, "")
        if not t_str:
            continue
        t_val = float(t_str)
        if t0 is None:
            t0 = t_val

        rel_t = t_val - t0
        if rel_t <= last_t:
            rel_t = last_t + 0.05
        last_t = rel_t

        tempos_csv.append(rel_t)
        for j in juntas:
            v_str = row.get(j, "")
            val = float(v_str) if v_str not in (None, "") else 0.0
            series_csv[j].append(val)

    if not tempos_csv:
        return {j: ([], []) for j in juntas}

    offset_t = max(0.0, tempo_aproximacao)
    tempos: List[float] = []
    series: Dict[str, List[float]] = {j: [] for j in juntas}

    if offset_t > 0.0:
        tempos.append(0.0)
        for j in juntas:
            fallback_ini = series_csv[j][0]
            v_ini = (
                float(pos_inicial_aprox[j])
                if (pos_inicial_aprox is not None and j in pos_inicial_aprox)
                else float(POSICAO_NEUTRA.get(j, fallback_ini))
            )
            series[j].append(v_ini)

    for idx_t, rel_t in enumerate(tempos_csv):
        tempos.append(rel_t + offset_t)
        for j in juntas:
            series[j].append(series_csv[j][idx_t])

    if retornar_neutro and tempos:
        t_final = tempos[-1] + max(0.2, duracao_retorno)
        tempos.append(t_final)
        for j in juntas:
            series[j].append(float(POSICAO_NEUTRA.get(j, 0.0)))

    return {j: (tempos, series[j]) for j in juntas}


class JointStatesRecorder(Node):
    """
    Grava /joint_states alinhando t = 0.0 ao instante em que o grupo começa
    a se mover de fato (evitando deslocamento por esperar o comando iniciar).
    """

    def __init__(self, juntas: List[str], limiar_movimento: float = 0.015):
        super().__init__("graficos_joint_states_recorder")
        self.juntas = juntas
        self.limiar_movimento = limiar_movimento

        self.baseline_pos: Optional[Dict[str, float]] = None
        self.t_movimento_inicio: Optional[float] = None
        self.raw_buffer: List[Tuple[float, Dict[str, float]]] = []
        self.records: List[Dict[str, float]] = []

        self.sub = self.create_subscription(
            JointState, "/joint_states", self._cb, 50
        )
        self.get_logger().info(
            "Aguardando movimento do grupo em /joint_states... "
            "(você pode iniciar o movimento.py agora; aperte Ctrl+C ao terminar)"
        )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _cb(self, msg: JointState):
        now = self._now_sec()
        if now <= 0.0:
            return

        pos_map = {n: float(p) for n, p in zip(msg.name, msg.position)}
        estado_grupo = {j: float(pos_map.get(j, 0.0)) for j in self.juntas}

        if self.t_movimento_inicio is None:
            if self.baseline_pos is None:
                self.baseline_pos = dict(estado_grupo)
                self.raw_buffer.append((now, estado_grupo))
                return

            moveu = any(
                abs(estado_grupo[j] - self.baseline_pos[j]) > self.limiar_movimento
                for j in self.juntas
            )
            if not moveu:
                for j in self.juntas:
                    self.baseline_pos[j] = (
                        0.9 * self.baseline_pos[j] + 0.1 * estado_grupo[j]
                    )
                self.raw_buffer.append((now, estado_grupo))
                if len(self.raw_buffer) > 30:
                    self.raw_buffer.pop(0)
                return

            self.t_movimento_inicio = now
            self.get_logger().info(
                f"Movimento detectado em ROS time {now:.2f}s -> definindo t = 0.0s."
            )

            for t_prev, est_prev in self.raw_buffer:
                t_rel_prev = t_prev - self.t_movimento_inicio
                if t_rel_prev >= -0.2:
                    rec = {"t_rel": t_rel_prev}
                    rec.update(est_prev)
                    self.records.append(rec)
            self.raw_buffer.clear()

        rec = {"t_rel": now - self.t_movimento_inicio}
        rec.update(estado_grupo)
        self.records.append(rec)

    def salvar_csv(self, caminho_saida: str):
        os.makedirs(os.path.dirname(os.path.abspath(caminho_saida)), exist_ok=True)
        with open(caminho_saida, mode="w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["t_rel"] + self.juntas)
            for rec in self.records:
                writer.writerow(
                    [f"{rec['t_rel']:.6f}"] + [f"{rec[j]:.8f}" for j in self.juntas]
                )
        self.get_logger().info(
            f"Log salvo em '{caminho_saida}' ({len(self.records)} amostras alinhadas)."
        )


def gravar_ground_truth_ros(
    juntas: List[str], caminho_saida: str, limiar_movimento: float = 0.015
) -> str:
    node = JointStatesRecorder(juntas, limiar_movimento=limiar_movimento)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.salvar_csv(caminho_saida)
        node.destroy_node()
    return caminho_saida


def carregar_log_gazebo(
    log_path: str, juntas: List[str]
) -> Dict[str, Tuple[List[float], List[float]]]:
    fieldnames, rows = _detect_and_read_csv(log_path)
    if not fieldnames or not rows:
        raise ValueError(f"Arquivo de log vazio ou inválido: {log_path}")

    t_col = "t_rel" if "t_rel" in fieldnames else fieldnames[0]
    tempos: List[float] = []
    series: Dict[str, List[float]] = {j: [] for j in juntas}

    for row in rows:
        t_str = row.get(t_col, "")
        if not t_str:
            continue
        tempos.append(float(t_str))
        for j in juntas:
            v_str = row.get(j, "")
            series[j].append(float(v_str) if v_str not in (None, "") else 0.0)

    return {j: (tempos, series[j]) for j in juntas}


def _interpolar_serie(
    t_alvo: List[float], t_orig: List[float], y_orig: List[float]
) -> List[float]:
    if not t_orig or not y_orig:
        return [0.0 for _ in t_alvo]
    if len(t_orig) == 1:
        return [y_orig[0] for _ in t_alvo]

    resultado: List[float] = []
    idx = 0
    n = len(t_orig)
    for t in t_alvo:
        if t <= t_orig[0]:
            resultado.append(y_orig[0])
            continue
        if t >= t_orig[-1]:
            resultado.append(y_orig[-1])
            continue
        while idx < n - 2 and t_orig[idx + 1] < t:
            idx += 1
        t1, t2 = t_orig[idx], t_orig[idx + 1]
        y1, y2 = y_orig[idx], y_orig[idx + 1]
        if t2 == t1:
            resultado.append(y2)
        else:
            alpha = (t - t1) / (t2 - t1)
            resultado.append(y1 + alpha * (y2 - y1))
    return resultado


def _pearson_r(xs: List[float], ys: List[float]) -> float:
    n = len(xs)
    if n < 2:
        return float("nan")
    mx = sum(xs) / n
    my = sum(ys) / n
    num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    den_x = math.sqrt(sum((x - mx) ** 2 for x in xs))
    den_y = math.sqrt(sum((y - my) ** 2 for y in ys))
    if den_x < 1e-12 or den_y < 1e-12:
        return float("nan")
    return num / (den_x * den_y)


def _fmt_num(v: float, casas: int = 4) -> str:
    if not math.isfinite(v):
        return "N/D"
    return f"{v:.{casas}f}"


def calcular_e_salvar_metricas(
    grupo: str,
    juntas: List[str],
    cmd_data: Dict[str, Tuple[List[float], List[float]]],
    gt_data: Dict[str, Tuple[List[float], List[float]]],
    tempo_aproximacao: float,
    saida_csv: str,
) -> None:
    offset_t = max(0.0, tempo_aproximacao)
    linhas_csv: List[Dict[str, str]] = []

    for nome_janela, t_ini_base, t_fim_base in POSES_JANELAS:
        if nome_janela == "Completa":
            t_ini = -1e9
            t_fim = 1e9
            titulo_janela = "Completa"
        else:
            t_ini = t_ini_base + offset_t
            t_fim = t_fim_base + offset_t
            titulo_janela = f"{nome_janela} ({t_ini:.2f}-{t_fim:.2f}s)"

        print(f"\n=== [{grupo}] JANELA: {titulo_janela} ===")
        print("| Articulação | RMSE (rad) | MAE (rad) | Erro Máx. Abs. (rad) | Pearson r |")
        print("|:---|---:|---:|---:|---:|")

        for junta in juntas:
            t_cmd, y_cmd = cmd_data.get(junta, ([], []))
            t_gt, y_gt = gt_data.get(junta, ([], []))

            if not t_cmd or not t_gt:
                rmse_s = mae_s = max_s = r_s = "N/D"
            else:
                t_max_cmd = t_cmd[-1]
                pares_gt = [(t, y) for t, y in zip(t_gt, y_gt) if t <= t_max_cmd]
                if len(pares_gt) < 2:
                    rmse_s = mae_s = max_s = r_s = "N/D"
                else:
                    t_gt_rec, y_gt_rec = map(list, zip(*pares_gt))
                    y_cmd_interp = _interpolar_serie(t_gt_rec, t_cmd, y_cmd)

                    refs: List[float] = []
                    reais: List[float] = []
                    erros_abs: List[float] = []
                    erros_sq: List[float] = []

                    for t_val, v_real, v_ref in zip(t_gt_rec, y_gt_rec, y_cmd_interp):
                        if t_ini <= t_val <= t_fim:
                            err = v_real - v_ref
                            refs.append(v_ref)
                            reais.append(v_real)
                            erros_abs.append(abs(err))
                            erros_sq.append(err * err)

                    if len(erros_abs) < 2:
                        rmse_s = mae_s = max_s = r_s = "N/D"
                    else:
                        rmse = math.sqrt(sum(erros_sq) / len(erros_sq))
                        mae = sum(erros_abs) / len(erros_abs)
                        max_ae = max(erros_abs)
                        r_val = _pearson_r(refs, reais)
                        rmse_s = _fmt_num(rmse, 4)
                        mae_s = _fmt_num(mae, 4)
                        max_s = _fmt_num(max_ae, 4)
                        r_s = _fmt_num(r_val, 3)

            print(f"| {junta} | {rmse_s} | {mae_s} | {max_s} | {r_s} |")
            linhas_csv.append(
                {
                    "grupo": grupo,
                    "janela": titulo_janela,
                    "articulacao": junta,
                    "rmse_rad": rmse_s,
                    "mae_rad": mae_s,
                    "max_abs_err_rad": max_s,
                    "pearson_r": r_s,
                }
            )

    os.makedirs(os.path.dirname(os.path.abspath(saida_csv)), exist_ok=True)
    with open(saida_csv, mode="w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(
            f,
            fieldnames=[
                "grupo",
                "janela",
                "articulacao",
                "rmse_rad",
                "mae_rad",
                "max_abs_err_rad",
                "pearson_r",
            ],
        )
        writer.writeheader()
        writer.writerows(linhas_csv)

    print(f"\n[OK] Métricas salvas em '{saida_csv}'.")


def gerar_graficos(
    grupo: str,
    juntas: List[str],
    cmd_data: Dict[str, Tuple[List[float], List[float]]],
    gt_data: Dict[str, Tuple[List[float], List[float]]],
    saida_dir: str,
    tempo_aproximacao: float = 1.0,
    mostrar: bool = False,
):
    try:
        import matplotlib.pyplot as plt
    except ImportError as exc:
        raise RuntimeError(
            "matplotlib não encontrado. Instale com: pip install matplotlib"
        ) from exc

    os.makedirs(saida_dir, exist_ok=True)
    offset_t = max(0.0, tempo_aproximacao)

    for junta in juntas:
        t_cmd, y_cmd = cmd_data[junta]
        t_gt, y_gt = gt_data[junta]

        if not t_cmd or not t_gt or not y_gt:
            print(f"[AVISO] Sem dados suficientes para a junta '{junta}'. Pulando.")
            continue

        # Recorta o ground truth do Gazebo para encerrar junto com a linha azul (t_cmd[-1])
        t_max_cmd = t_cmd[-1]
        pares_gt = [(t, y) for t, y in zip(t_gt, y_gt) if t <= t_max_cmd]
        if not pares_gt:
            print(
                f"[AVISO] Sem dados de ground truth dentro do intervalo para '{junta}'. Pulando."
            )
            continue
        t_gt, y_gt = map(list, zip(*pares_gt))

        y_cmd_interp = _interpolar_serie(t_gt, t_cmd, y_cmd)
        diffs = [(a - b) ** 2 for a, b in zip(y_cmd_interp, y_gt)]
        rmse = (sum(diffs) / len(diffs)) ** 0.5

        fig, ax = plt.subplots(figsize=(11.5, 5.5))

        ax.plot(
            t_cmd,
            y_cmd,
            label="Enviado (Comando CSV)",
            linewidth=2.0,
            linestyle="-",
        )
        ax.plot(
            t_gt,
            y_gt,
            label="Ground Truth Gazebo (/joint_states)",
            linewidth=1.8,
            linestyle="--",
        )

        # Rótulos na mesma linha logo acima do topo do gráfico, sem sobreposição
        trans_topo = ax.get_xaxis_transform()
        x_lim_min, x_lim_max = ax.get_xlim()
        largura_x = max(x_lim_max - x_lim_min, 1.0)
        ultimo_x_rotulo = None

        for t_mark, rotulo in MARCOS_TEMPO:
            t_mark_deslocado = t_mark + offset_t
            ax.axvline(
                x=t_mark_deslocado,
                color="#888888",
                linestyle=":",
                linewidth=1.1,
                alpha=0.8,
            )
            if (
                ultimo_x_rotulo is None
                or (t_mark_deslocado - ultimo_x_rotulo) / largura_x >= 0.09
            ):
                ax.text(
                    t_mark_deslocado,
                    1.015,
                    rotulo,
                    transform=trans_topo,
                    ha="center",
                    va="bottom",
                    fontsize=7.5,
                    color="#333333",
                    clip_on=False,
                )
                ultimo_x_rotulo = t_mark_deslocado

        ax.set_title(
            f"{grupo} — {junta} | Comando vs. Ground Truth Gazebo (RMSE: {rmse:.4f} rad)",
            pad=26,
        )
        ax.set_xlabel("Tempo relativo ao início do movimento (s)")
        ax.set_ylabel("Posição articular (rad)")
        ax.grid(True, linestyle="--", alpha=0.35)
        ax.legend(loc="best")

        fig.tight_layout()
        caminho_img = os.path.join(saida_dir, f"grafico_{grupo}_{junta}.png")
        fig.savefig(caminho_img, dpi=150, bbox_inches="tight")
        print(f"[OK] Gerado: {caminho_img}")

        if mostrar:
            plt.show()
        else:
            plt.close(fig)


def parse_args(ros_args=None):
    parser = argparse.ArgumentParser(
        description="Gera gráficos por junta e métricas por pose comparando comando enviado vs. ground truth do Gazebo."
    )
    parser.add_argument(
        "grupo",
        nargs="?",
        default="braco_direito",
        choices=list(GRUPOS_JUNTA.keys()),
        help="Grupo articular a plotar (padrão: braco_direito)",
    )
    parser.add_argument(
        "--csv",
        default=CSV_REF_PADRAO,
        help=f"CSV de referência com os valores enviados (padrão: {CSV_REF_PADRAO})",
    )
    parser.add_argument(
        "--log",
        default=None,
        help="Caminho de um CSV já gravado de /joint_states. Se omitido, grava ao vivo via ROS 2.",
    )
    parser.add_argument(
        "--salvar-log",
        default=None,
        help="Caminho para salvar o CSV gravado de /joint_states (padrão: log_gazebo_<grupo>.csv)",
    )
    parser.add_argument(
        "--saida-metricas",
        default=None,
        help="Caminho do CSV de métricas (padrão: metricas_<grupo>.csv)",
    )
    parser.add_argument(
        "--limiar",
        type=float,
        default=0.015,
        help="Desvio mínimo em radianos para detectar o início do movimento (padrão: 0.015)",
    )
    parser.add_argument(
        "--tempo-aproximacao",
        type=float,
        default=1.0,
        help="Mesmo tempo (s) de aproximação inicial usado no movimento.py (padrão: 1.0)",
    )
    parser.add_argument(
        "--saida-dir",
        default="graficos_saida",
        help="Pasta onde os PNGs serão salvos (padrão: graficos_saida)",
    )
    parser.add_argument(
        "--retornar-neutro",
        action="store_true",
        help="Inclui o ponto final de retorno neutro na curva de referência enviada",
    )
    parser.add_argument(
        "--duracao-retorno",
        type=float,
        default=2.0,
        help="Duração do retorno neutro se --retornar-neutro for usado (padrão: 2.0)",
    )
    parser.add_argument(
        "--mostrar",
        action="store_true",
        help="Abre as janelas dos gráficos além de salvar os PNGs",
    )
    args, _ = parser.parse_known_args(ros_args)
    return args


def main(args=None):
    cli_args = parse_args(args)
    juntas = GRUPOS_JUNTA[cli_args.grupo]

    if cli_args.log:
        gt_data = carregar_log_gazebo(cli_args.log, juntas)
    else:
        log_out = cli_args.salvar_log or f"log_gazebo_{cli_args.grupo}.csv"
        rclpy.init(args=args)
        try:
            gravar_ground_truth_ros(
                juntas=juntas,
                caminho_saida=log_out,
                limiar_movimento=cli_args.limiar,
            )
        finally:
            if rclpy.ok():
                rclpy.shutdown()
        gt_data = carregar_log_gazebo(log_out, juntas)

    pos_inicial_aprox = {
        j: gt_data[j][1][0] for j in juntas if gt_data[j][1]
    }

    cmd_data = carregar_referencia_csv(
        csv_path=cli_args.csv,
        juntas=juntas,
        tempo_aproximacao=cli_args.tempo_aproximacao,
        pos_inicial_aprox=pos_inicial_aprox,
        retornar_neutro=cli_args.retornar_neutro,
        duracao_retorno=cli_args.duracao_retorno,
    )

    gerar_graficos(
        grupo=cli_args.grupo,
        juntas=juntas,
        cmd_data=cmd_data,
        gt_data=gt_data,
        saida_dir=cli_args.saida_dir,
        tempo_aproximacao=cli_args.tempo_aproximacao,
        mostrar=cli_args.mostrar,
    )

    saida_metricas = cli_args.saida_metricas or f"metricas_{cli_args.grupo}.csv"
    calcular_e_salvar_metricas(
        grupo=cli_args.grupo,
        juntas=juntas,
        cmd_data=cmd_data,
        gt_data=gt_data,
        tempo_aproximacao=cli_args.tempo_aproximacao,
        saida_csv=saida_metricas,
    )


if __name__ == "__main__":
    main()