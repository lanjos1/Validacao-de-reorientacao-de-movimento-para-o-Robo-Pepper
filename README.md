# Validacao-de-reorientacao-de-movimento-para-o-Robo-Pepper

Projeto desenvolvido em **ROS 2 Galactic** com o objetivo de implementar e avaliar, em ambiente de simulação (**Ignition Gazebo + MoveIt 2**), um pipeline de captura de pose 3D, processamento, casamento e otimização de *motion retargeting* para a imitação de movimentos corporais humanos (do tronco para cima) no robô humanoide **Pepper**, a partir de dados adquiridos por uma câmera estéreo **Stereolabs ZED 2 / ZED 2i** (`.svo2`), estabelecendo a infraestrutura metodológica para a futura extração de parâmetros cinemático-emocionais.

---

## Vídeo de Demonstração

* **[Assistir à execução simultânea no Ignition Gazebo (`movimento_2.py`)](https://drive.google.com/file/d/1Pm0scw0WXuZFu1-gPIy9mVsjsCqPCY7a/view?usp=drivesdk)**

---

## Créditos e Trabalhos Base

### 1. Modelo Digital Twin do Pepper (Ignition Gazebo & MoveIt 2)
A descrição do robô e a configuração de simulação incluídas neste repositório têm como base o trabalho desenvolvido por Sekkat et al. ([pepper_ign_moveit2](https://github.com/HibaSekkat/pepper_ign_moveit2)):

```bibtex
@article{sekkat2024beyond,
  title={Beyond simulation: Unlocking the frontiers of humanoid robot capability and intelligence with Pepper's open-source digital twin},
  author={Sekkat, Hiba and Moutik, Oumaima and El Kari, Badr and Chaibi, Yassine and Tchakoucht, Taha Ait and Alaoui, Ahmed El Hilali},
  journal={Heliyon},
  volume={10},
  number={14},
  year={2024},
  publisher={Elsevier}
}
```

### 2. Body Tracking & Retargeting
O processo de *body tracking* e mapeamento cinemático baseia-se também na abordagem apresentada em:
* [GVLabRobotics/pepper-blazepose](https://github.com/GVLabRobotics/pepper-blazepose)

---

## Pré-requisitos e Ambiente

* **Sistema Operacional:** Ubuntu (Linux) com **Docker** configurado
* **Middleware & Simulação (dentro do container):**
  * ROS 2 Galactic
  * Ignition Gazebo (`ros_ign_gazebo`)
  * MoveIt 2 (`pepper_robot_moveit_config`)
  * Python 3 com `rclpy` e `matplotlib`

---

## Passo a Passo de Execução

### 1. Iniciar o Container Docker
Na máquina hospedeira, navegue até a pasta do projeto e execute o script de inicialização (o container é efêmero — removido automaticamente ao ser encerrado — e possui volume mapeado para o diretório local):

```bash
cd ~/Documents/Visao_Robotica/pepper
./run.sh
```

### 2. Iniciar o Ignition Gazebo e o MoveIt 2
Dentro do container, carregue o workspace do ROS 2 e inicie a simulação completa do Pepper:

```bash
cd /root/ws
source install/setup.bash
ros2 launch pepper_robot gz.launch.py
```

### 3. Abrir um Segundo Terminal no Container
Em outro terminal na máquina hospedeira, conecte-se ao container em execução e acesse o diretório do pacote `pepper_robot`:

```bash
docker exec -it pepper_container bash
cd /root/ws/src/pepper_robot
```

*(Opcional)* Garanta permissão de execução aos scripts Python:

```bash
chmod +x movimento.py movimento_2.py graficos.py calcular_metricas_poses.py gravar_joint_states.py
```

---

## Execução Simultânea e Coleta de Dados

### Mover todas as partes do robô simultaneamente (`movimento_2.py`)
Para executar os grupos articulares (`braco_direito`, `braco_esquerdo` e `cabeca`) ao mesmo tempo — ideal para visualização completa ou gravação de vídeo:

```bash
python3 movimento_2.py todos --t-start 10.0 --t-end 16 --retornar-neutro --ros-args -p use_sim_time:=true
```

### Gerar tabela de juntas e limites articulares (`gravar_joint_states.py`)
Para registrar os estados publicados em `/joint_states` e gerar a tabela com os valores mínimos, máximos e limites articulares observados durante a execução do `movimento_2.py`:

```bash
python3 gravar_joint_states.py --ros-args -p use_sim_time:=true
```

---

## Validação Quantitativa e Gráficos por Grupo

Para sincronizar automaticamente o eixo de tempo (`t = 0.0s`) com o início real do movimento do robô no simulador, execute o fluxo abaixo para cada parte do corpo (`braco_direito`, `braco_esquerdo`, `cabeca`). Inicie primeiro o script de monitoramento (Terminal 2) e em seguida o reprodutor de trajetória (Terminal 3).

### Passo 1 — Iniciar o monitoramento de métricas e gráficos (Terminal 2)

```bash
python3 calcular_metricas_poses.py braco_direito --retornar-neutro --ros-args -p use_sim_time:=true
```

> O script ficará aguardando o início do movimento em `/joint_states`. **Pressione `Ctrl+C` apenas após o robô finalizar toda a execução** para:
> * salvar o log (`log_gazebo_<grupo>.csv`);
> * gerar os gráficos comparativos em `graficos_saida/`;
> * exportar a tabela com **RMSE, MAE, Erro Máximo Absoluto e Coeficiente de Correlação de Pearson ($r$)** por pose (`metricas_<grupo>.csv`).

### Passo 2 — Executar a trajetória do grupo no Pepper (Terminal 3)
Abra um terceiro terminal (`docker exec -it pepper_container bash`), entre em `/root/ws/src/pepper_robot` e dispare o mesmo grupo articular:

```bash
python3 movimento.py braco_direito --retornar-neutro --ros-args -p use_sim_time:=true
```

### Alternativa — apenas gráficos e RMSE (`graficos.py`)
Caso deseje gerar apenas os gráficos e o RMSE, sem o relatório completo das demais métricas por pose, utilize o `graficos.py` no Passo 1:

```bash
python3 graficos.py braco_direito --retornar-neutro --ros-args -p use_sim_time:=true
```

---

## Segmentação Temporal do Vídeo de Referência (ZED 2i)

O vídeo gravado com a câmera estéreo ZED 2i contém movimentos da parte superior do corpo divididos em **6 poses sequenciais**, utilizadas como marcos verticais nos gráficos e janelas de avaliação gerados por `graficos.py` e `calcular_metricas_poses.py`:

| Pose | Frame Inicial | Tempo Inicial | Frame Final | Tempo Final |
| :--- | :---: | :---: | :---: | :---: |
| **Primeira pose** | Frame 49 | `3.25s` | Frame 118 | `7.82s` |
| **Segunda pose** | Frame 118 | `7.82s` | Frame 181 | `12.00s` |
| **Terceira pose** | Frame 181 | `12.00s` | Frame 241 | `15.98s` |
| **Quarta pose** | Frame 241 | `15.98s` | Frame 304 | `20.16s` |
| **Quinta pose** | Frame 304 | `20.16s` | Frame 330 | `21.88s` |
| **Sexta pose** | Frame 330 | `21.88s` | Frame 427 | `28.31s` |

---

## Referência dos Scripts

### `movimento.py`
Movimenta o robô por grupo articular (`braco_direito`, `braco_esquerdo`, `cabeca` ou `tronco`), publicando comandos `trajectory_msgs/msg/JointTrajectory` a partir de um arquivo CSV.

* **`grupo`** *(argumento posicional)*: define qual grupo articular será movimentado (`braco_direito`, `braco_esquerdo`, `cabeca` ou `tronco`; padrão: `braco_direito`).
* **`--csv`**: caminho do arquivo CSV de entrada (padrão: `trajetoria_pepper_v2_alta_res.csv`).
* **`--t-start` e `--t-end`**: filtram o intervalo de tempo (`TimeStamp`, em segundos) do CSV para reproduzir apenas um trecho ou pose específica.
* **`--max-pontos`**: limita a quantidade máxima de pontos enviados do CSV (útil para testes rápidos).
* **`--tempo-aproximacao`**: tempo (em segundos) para aproximar suavemente da pose atual até o início do CSV (padrão: `1.0`).
* **`--retornar-neutro` (ou `--retornar-zero`)**: adiciona um ponto final suave levando todas as juntas do grupo para `POSICAO_NEUTRA`.
* **`--duracao-retorno`**: tempo (em segundos) após o último ponto do CSV para concluir o retorno à posição neutra (padrão: `2.0`).
* **`--tempo-extra`**: tempo adicional (em segundos) de monitoramento de `/joint_states` após o término da trajetória antes de encerrar o nó.

### `movimento_2.py`
Movimenta múltiplos grupos ou o robô todo simultaneamente (utilizado para execução completa e gravação do [vídeo de demonstração](https://drive.google.com/file/d/1Pm0scw0WXuZFu1-gPIy9mVsjsCqPCY7a/view?usp=drivesdk)).

* **`grupo` / `--grupos`**: aceita `todos` (executa `braco_direito`, `braco_esquerdo` e `cabeca` em paralelo) ou uma lista explícita de grupos (ex.: `--grupos braco_direito braco_esquerdo cabeca`).
* **Demais parâmetros** (`--csv`, `--t-start`, `--t-end`, `--tempo-aproximacao`, `--retornar-neutro`, `--duracao-retorno`, `--tempo-extra`): funcionam da mesma forma que no `movimento.py`, sincronizados em um mesmo instante inicial.

### `calcular_metricas_poses.py`
Registra os estados reais das juntas no Gazebo (`/joint_states`), alinha temporalmente com a referência comandada, gera os gráficos individuais por junta e calcula todas as métricas quantitativas (**RMSE, MAE, Erro Máximo Absoluto e Coeficiente de Correlação de Pearson $r$**), tanto na janela completa quanto em cada uma das 6 poses.

* **`grupo`** *(argumento posicional)*: grupo articular a ser avaliado (`braco_direito`, `braco_esquerdo`, `cabeca` ou `tronco`; padrão: `braco_direito`).
* **`--csv`**: CSV de referência com os ângulos comandados (padrão: `trajetoria_pepper_v2_alta_res.csv`).
* **`--log`**: caminho de um log `/joint_states` já gravado anteriormente (permite recalcular métricas e gráficos offline).
* **`--salvar-log`**: caminho do CSV de saída do *ground truth* gravado (padrão: `log_gazebo_<grupo>.csv`).
* **`--saida-metricas`**: caminho do CSV de saída das métricas calculadas (padrão: `metricas_<grupo>.csv`).
* **`--limiar`**: deslocamento mínimo (em radianos) para detectar automaticamente o instante `t = 0.0s` do início do movimento (padrão: `0.015`).
* **`--tempo-aproximacao`**: tempo (em segundos) de aproximação inicial utilizado na execução (padrão: `1.0`).
* **`--saida-dir`**: diretório onde as imagens `.png` serão salvas (padrão: `graficos_saida`).
* **`--retornar-neutro`**: inclui a rampa final de retorno neutro na curva de referência comandada.
* **`--mostrar`**: exibe as janelas interativas do `matplotlib` além de salvar os arquivos `.png`.

### `graficos.py`
Versão focada exclusivamente na geração dos gráficos comparativos e no cálculo do RMSE global por junta para o grupo selecionado. Compartilha os mesmos parâmetros de linha de comando do `calcular_metricas_poses.py` (`grupo`, `--csv`, `--log`, `--salvar-log`, `--limiar`, `--tempo-aproximacao`, `--saida-dir`, `--retornar-neutro`, `--mostrar`), exceto `--saida-metricas`.

### `gravar_joint_states.py`
Assina o tópico `/joint_states` durante a execução de `movimento_2.py` e gera a tabela consolidada com os valores e limites articulares atingidos pelas juntas do robô.
