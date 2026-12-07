# Entrega Final de Robótica: Transporte de Pacotes no Galpão

Um robô diferencial autônomo executa a missão logística da Prova 04 (`warehouse_task_challenge`) no ambiente **AWS Small Warehouse**. O sistema combina **Nav2** para navegação autônoma, **AMCL** para localização sobre um mapa gerado por **SLAM** e uma **árvore de comportamentos** (*BehaviorTree.CPP v3*) para planejamento e replanejamento de tarefas — operando sob ruído no LiDAR, na odometria e nos motores.

> **Vídeo de execução bem-sucedida:** *(inserir link)*  
> **Guia técnico e de apresentação:** consulte **[docs/GUIA_APRESENTACAO.md](docs/GUIA_APRESENTACAO.md)** para detalhes do funcionamento interno, trechos-chave de código e divisão da apresentação.

---

## Resultados Obtidos

### Cenário estático (evento dinâmico ativo e ruído habilitado)

| Execução | Planejamento | Sequência | Execução | Replanejamento | Tempo | **Total** |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 1 (`v_max = 0,55 m/s`) | 8,0 | 5,0 | 8,0 | 6,0 | 1,39 | **28,39 / 30** |
| 2 (`v_max = 0,70 m/s`, espera do Nav2 ativa) | 8,0 | 5,0 | 8,0 | 6,0 | 1,87 | **28,87 / 30** |

### Cenário sorteado (`mission.randomize: true`, estações deslocadas até $0,25\text{ m}$)

| Execução | Semente | Estação bloqueada | **Total** | Observações |
| :--- | :---: | :---: | :---: | :--- |
| 3 (versão anterior) | `1983152139` | `PACK_A` | **23,57 / 30** | Travou na quina da estante após `RACK_D`; tempo esgotado com 4/7 tarefas concluídas |
| 4 (com correção) | `1983152139` | `PACK_A` | **28,84 / 30** | Mesma semente, 7/7 tarefas concluídas |
| 5 (com correção) | `1333514815` | `PACK_B` | **28,93 / 30** | Nova semente, 7/7 tarefas concluídas sem tentativas extras |

Nas execuções completas, a única pontuação abaixo do teto ocorre na eficiência temporal, que decai linearmente com o tempo de missão (cerca de $220\text{--}230\text{ s}$).

---

## Pacotes do Workspace

| Pacote | Origem | Responsabilidade |
| :--- | :--- | :--- |
| `aws-robomaker-small-warehouse-world` | AWS (`branch ros2`) | Ambiente de simulação do galpão no Gazebo |
| `warehouse_task_challenge` | Docente | Avaliador da prova, estações, obstáculos móveis e eventos dinâmicos |
| `warehouse_robot` | Equipe | Modelo URDF/xacro, nós de ruído, configuração de SLAM/Nav2, mapa e *launch files* |
| `warehouse_mission` | Equipe | Árvore de comportamentos, planejador ótimo e *launch* integrado da missão |

### Estrutura dos pacotes desenvolvidos pela equipe

```text
warehouse_robot/                         # ament_python
├── urdf/warehouse_bot.urdf.xacro        # robô diferencial, LiDAR ruidoso e plugin diff_drive
├── warehouse_robot/
│   ├── odom_noise.py                    # odometria ruidosa (/odom e TF odom -> base_footprint)
│   ├── cmd_vel_noise.py                 # ruído de atuação (/cmd_vel -> /cmd_vel_actual)
│   ├── reactive_mapper.py               # explorador reativo para geração do mapa
│   └── explore.py                       # explorador alternativo por waypoints via Nav2
├── config/
│   ├── nav2_params.yaml                 # parâmetros de AMCL, planejador, DWB e costmaps
│   └── slam_toolbox.yaml                # configuração do SLAM
├── maps/warehouse.{pgm,yaml}            # mapa da região da missão
├── worlds/small_warehouse_topview.world # cena sem telhado, câmera superior e sem sombras
└── launch/                              # scripts de inicialização (robô, mapeamento e navegação)

warehouse_mission/                       # ament_cmake (C++17)
├── behavior_trees/mission.xml           # definição da árvore de comportamentos (compatível com Groot)
├── src/mission_bt.cpp                   # nós da árvore e planejador ótimo por programação dinâmica
└── launch/mission.launch.py             # inicialização completa (robô + Nav2 + árvore)
```

---

## Instalação

Ambiente testado em **Ubuntu 22.04**, **ROS 2 Humble (Desktop)** e **Gazebo 11 (Classic)**.

```bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-behaviortree-cpp-v3 \
  nlohmann-json3-dev \
  ros-humble-xacro \
  ros-humble-gazebo-ros-pkgs

mkdir -p ~/robotica_ws/src && cd ~/robotica_ws/src
git clone --depth 1 --branch ros2 https://github.com/aws-robotics/aws-robomaker-small-warehouse-world.git
git clone https://github.com/davihdsantos/warehouse_task_challenge.git

# Copie os pacotes warehouse_robot e warehouse_mission deste repositório para ~/robotica_ws/src/
# e aplique o arquivo de configuração da prova:
cp config_desafio/challenge.yaml warehouse_task_challenge/config/challenge.yaml

cd ~/robotica_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

---

## Como Executar

Verifique `warehouse_task_challenge/config/challenge.yaml` (já pré-configurado via `config_desafio/challenge.yaml`):

```yaml
challenge:
  robot_name: "warehouse_bot"      # deve corresponder ao modelo spawnado
  require_plan_submission: true    # plano calculado pela equipe (8 + 5 pontos)
simulation:
  mapping_mode: false
  # Opcional (apenas visualização): galpão sem telhado, câmera superior e sem sombras.
  # Informe o caminho absoluto local ou deixe "" para usar o mundo padrão da AWS.
  warehouse_world: "/home/<usuario>/robotica_ws/src/warehouse_robot/worlds/small_warehouse_topview.world"
mission:
  randomize: false                 # true habilita o sorteio oficial do cenário
dynamic_event:
  enabled: true                    # ativa bloqueio de PACK e tarefas T6/T7 (replanejamento)
```

1. **Terminal 1 — Ambiente e avaliador:**
   ```bash
   ros2 launch warehouse_task_challenge arena.launch.py
   ```
   *(Opcional: adicione `headless:=true` para rodar sem interface gráfica do Gazebo.)*

2. **Terminal 2 — Robô, Nav2 e árvore de comportamentos (inicia a missão automaticamente):**
   ```bash
   ros2 launch warehouse_mission mission.launch.py
   ```
   *(Opcional: use `rviz:=false` para desabilitar a abertura do RViz.)*

3. **Monitoramento da pontuação:**
   ```bash
   ros2 topic echo /challenge04/score
   ```

4. **Visualização da árvore ao vivo no Groot:** abra a aba *Monitor* e conecte em `localhost`, porta `1666`.

### Geração de mapa (opcional)

```bash
# Configure simulation.mapping_mode: true em challenge.yaml
ros2 launch warehouse_task_challenge arena.launch.py
ros2 launch warehouse_robot robot.launch.py
ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
  --params-file ~/robotica_ws/src/warehouse_robot/config/slam_toolbox.yaml -p use_sim_time:=true
ros2 run warehouse_robot reactive_mapper --ros-args -p use_sim_time:=true
ros2 run nav2_map_server map_saver_cli -f ~/robotica_ws/src/warehouse_robot/maps/warehouse
```

---

## Arquitetura do Sistema

```text
Gazebo ── /scan (LiDAR com ruído gaussiano, \sigma = 3 cm) ─────────┐
   │                                                                ▼
   └─ diff_drive ─ /odom_ideal ─► odom_noise ─► /odom + TF odom->base ─► AMCL (map->odom)
        ▲                                                                │
   /cmd_vel_actual ◄─ cmd_vel_noise ◄─ /cmd_vel ◄─ Nav2 (planner + DWB) ◄┘
                                                    ▲ NavigateToPose
   avaliador ◄─ /challenge04/commands ─ mission_bt (árvore de comportamentos)
             ─► /challenge04/events   ─►
```

### Relação com as práticas da disciplina

| Prática / Tema | Implementação no projeto |
| :--- | :--- |
| Modelagem de robô e simulação (ROS 2 + Gazebo) | `warehouse_robot/urdf/warehouse_bot.urdf.xacro` e `launch/robot.launch.py` |
| Odometria e ruído no movimento | `odom_noise.py` (ruído multiplicativo e *random walk* no giro) e `cmd_vel_noise.py` (erro de atuação) |
| SLAM (`slam_toolbox`) | LiDAR ruidoso no URDF, `config/slam_toolbox.yaml` e mapa em `maps/` |
| Localização por filtro de partículas (AMCL) | AMCL configurado com `alpha1..5 = 0.3` para lidar com odometria ruidosa (`config/nav2_params.yaml`) |
| Navegação autônoma (Nav2) | `config/nav2_params.yaml`: planejador NavFn ($\text{A}^*$), controlador DWB e camadas de obstáculos móveis |
| Planejamento de tarefas (Behavior Tree) | `warehouse_mission/behavior_trees/mission.xml` e `src/mission_bt.cpp` |

### Árvore de comportamentos

```text
Sequence
├── WaitForSystem          (aguarda avaliador, Nav2 e localização prontos)
├── StartChallenge         (aciona /challenge04/start)
├── PlanMission            (consulta tarefas -> calcula plano ótimo -> envia submit_plan)
└── ReactiveFallback
    ├── IsMissionFinished  (verifica evento FINISHED)
    └── ReactiveFallback   (reavaliado a cada tick)
        ├── ForceFailure(Sequence: IsReplanNeeded -> PlanMission -> replan_ack)
        ├── ForceFailure(Sequence: GetNextTask -> NavigateToStation -> CompleteTask)
        └── WaitForEvent
```

* **Planejamento ótimo:** `PlanMission` resolve por programação dinâmica sobre subconjuntos ($\mathcal{O}(2^n \cdot n^2)$, $n \le 7$) a ordem de menor distância euclidiana respeitando precedências, a partir da pose estimada pelo AMCL — alinhado ao critério de eficiência de rota do avaliador.
* **Replanejamento dinâmico:** ao receber `DYNAMIC_CHANGE`, o `ReactiveFallback` interrompe a navegação ativa e cancela a meta no Nav2. Em seguida, a árvore reconsulta as tarefas, submete o novo plano (incorporando `T6`/`T7` e redirecionamentos) e envia `replan_ack`. `NavigateToStation` evita enviar metas para estações bloqueadas, preservando a pontuação de replanejamento.
* **Critério de chegada:** o sucesso do deslocamento baseia-se no evento `ARRIVED` do avaliador (tolerância de $0,65\text{ m}$ na pose verdadeira), cancelando a meta do Nav2 imediatamente após a confirmação para ganhar tempo.

---

## Principais Problemas Encontrados e Soluções

* **Perda de tração nas rodas:** rodas e rodízios tocavam o solo na mesma cota, e o `minDepth` concentrava o peso nos rodízios. **Solução:** elevar os rodízios em $2\text{ mm}$.
* **Leitura do próprio robô no LiDAR:** o plano de varredura ficava $2,5\text{ cm}$ acima do topo da base, gerando leituras espúrias entre $0,12\text{ m}$ e $0,27\text{ m}$. **Solução:** posicionar o LiDAR em um mastro $10\text{ cm}$ acima da base e configurar alcance mínimo de $0,30\text{ m}$ no sensor, no SLAM, no AMCL e nos *costmaps*.
* **Recusa do primeiro objetivo pelo Nav2:** a ação `navigate_to_pose` podia responder antes de o Nav2 concluir a ativação no ciclo de vida, fazendo a missão iniciar antes de o robô poder se mover. **Solução:** `WaitForSystem` consulta `/bt_navigator/get_state` e só inicia a prova quando o Nav2 está ativo.
* **Distorção do mapa ao norte do galpão:** trajetos longos acumulavam erro ododométrico e impediam o fechamento de laço no SLAM. **Solução:** restringir o mapa à área útil da missão ($y < 1,5\text{ m}$) em um percurso em laço passando duas vezes próximo a `HOME`.
* **Pontos `RACK` sobre a área das estantes:** o feixe do LiDAR passa entre vãos das estantes e o mapa registra apenas os apoios/pés. Testes no Gazebo confirmaram que o robô transita entre os níveis e alcança os pontos de coleta.
* **Travamento na quina das estantes em cenários sorteados:** cancelar o Nav2 logo após `ARRIVED` ($0,65\text{ m}$) podia deixar o robô encostado em painéis laterais sem espaço para girar. **Solução:** `NavigateToStation` consulta o *costmap* global e só encerra antecipadamente em área livre (`custo < 40`), mantendo o deslocamento até o objetivo do Nav2 quando próximo a obstáculos; além disso, a inflação do *costmap* global foi elevada ($0,60\text{ m}$, `cost_scaling_factor = 2,5`) para afastar rotas das quinas.
* **Falha pontual de planejamento perto de `PACK_B`:** carrinhos móveis marcados no *costmap* global podem obstruir temporariamente o alvo. **Solução:** repetir com `RetryUntilSuccessful` até a rota ficar viável.

---

## Trabalhos Futuros / Melhorias

* Fusão de IMU e odometria via EKF (`robot_localization`) antes do AMCL para reduzir deriva.
* Avaliação do controlador MPPI e do planejador Smac para trajetórias mais suaves em torno de carrinhos móveis.
* Utilização do custo real de navegação (comprimento do caminho no Nav2) no planejador em substituição à distância euclidiana.
* Modelagem preditiva de obstáculos móveis no *costmap* (camada com velocidade).

---

## Contribuições da Equipe

Consulte **[DIVISAO_E_CONTRIBUICOES.md](DIVISAO_E_CONTRIBUICOES.md)** para o detalhamento das responsabilidades individuais e das atividades realizadas em conjunto.

| Integrante | Responsabilidade principal |
| :--- | :--- |
| Davison Tavares Da Silva | Parte 1 — Robô, ruído e mapa |
| Ulderico Queiroz Neto | Parte 2 — Localização e navegação |
| Guilherme Augusto De Oliveira | Parte 3 — Planejamento de tarefas com Behavior Tree |
| Todos os integrantes | Demais pontos e etapas desenvolvidos em conjunto |
