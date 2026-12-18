# Ambiente ROS 2 para controle CBF de manipuladores Universal Robots

Ambiente reproduzível para pesquisa de controle restrito no espaço de tarefa com
Control Barrier Functions (CBFs), programas quadráticos (QPs) e métricas de
distância diferenciáveis. A mesma interface comanda a planta simulada e o robô
real: velocidades articulares em
`/forward_velocity_controller/commands`.

> **Estado atual — revisão experimental 0.6.45:** infraestrutura Docker `0.2.0`,
> `ur_cbf_bringup` `0.3.24` e `ur_cbf_control` `0.6.45`. A tarefa de
> manipulação pick-and-place usa exatamente três alvos cartesianos: cubo,
> caixa e HOME. Não são inseridos waypoints explícitos de aproximação,
> elevação ou retração; as CBFs da mesa e do cubo protegem o deslocamento direto
> até o alvo. As CBFs de autocolisão e de fronteira do workspace permanecem no modo
> `enforce`. A cena usa mesa de altura `0,15 m`, cubo em `[-0,35, 0, 0,17]` e
> caixa em `[-0,30, 0,18]`, no frame `base_link`. O HOME padrão preserva x/y da
> pose inicial capturada, mas limita sua altura a `0,30 m`. A pose da pega usa orientação vertical com yaw
> fixo, mantendo os dedos paralelos às faces do cubo. Os quatro volumes laterais
> da RG2 acompanham a abertura comandada tanto no RViz quanto na geometria usada
> pela CBF. A mesa é um obstáculo cilíndrico finito e fica em `enforce` nos três
> cenários. No perfil `challenging`, os limites são `0,08 m/s` no espaço
> cartesiano e `0,60 rad/s` nas juntas.

## Estado atual — dez/2026

- **Backend único UAIbot com primitivas exatas:** todas as CBFs geométricas
  (autocolisão, mesa cilíndrica, cubo orientado e diagnóstico da caixa)
  utilizam exclusivamente o backend UAIbot (`distance_backend:=uaibot`, padrão)
  sobre as 19 primitivas exatas (`Ball`, `Cylinder`, `Box`) com cache
  compartilhado de frames DH/Jacobianos e warm-start (o antigo backend
  alternativo foi removido).
- **Comparativo Smooth Distance ligada (GAP) vs desligada (Euclidiano):**
  controlado diretamente pelos parâmetros `uaibot_distance_h` e
  `uaibot_distance_eps` (com `uaibot_distance_mode:=auto`, C++ quando
  disponível):
  - **Smooth Distance LIGADA (GAP, padrão):** `uaibot_distance_h:=0.001`,
    `uaibot_distance_eps:=0.0005` m;
  - **Smooth Distance DESLIGADA (Euclidiano exato):** `uaibot_distance_h:=0.0`,
    `uaibot_distance_eps:=0.0`.
- **Conjunto 10+3 validado:** 10 cenários nominais de manipulação (ids
  `robust_01` a `robust_10`, 10/10 convergência cinemática headless, `0` erros
  de QP) e 3 cenários extremos onde as CBFs impedem a tarefa com segurança
  (fronteira do workspace, mesa alta/alcance e mesa alta interna — viável desde
  `t = 0` com geometria exata UAIbot). Custo medido do ciclo das 4 CBFs
  ≈10,1–10,6 ms (orçamento de 20 ms a 50 Hz).
- **Janela de contato da CBF do cubo (`30 mm`) e validação no Gazebo
  (18/12/2026):** `cube_cbf_contact_activation_distance` padrão reduzido para
  `0,03 m` (`30 mm`) após a sessão de validação no Gazebo em 18/12/2026:
  - `robust_01`: aprovado com erro final de `0,75 mm`;
  - `robust_10`: aprovado e sem toque leve da pinça na beirada do cubo com a
    janela de `30 mm`;
  - `robust_04`: sucesso cinemático, porém elevação física de `8,37 mm` abaixo
    do limiar de `10 mm`;
  - extremo 03 (`extreme_03`): retido em `h = 0` sem colisão.
- **Branches:** `feature/cbf-formulation` (base), `feature/robustez-velocidade`
  (robustez/velocidade + verificação do cubo),
  `feature/distancias-diferenciaveis` (UAIbot único, GAP vs Euclidiano) e
  marco funcional `marco-funcional-gazebo-2026-12-17` preservado para retorno
  seguro.
- **Reproduzir:** benchmark headless com
  `scripts/run_headless_manipulation_benchmark.py` (escrita incremental,
  `--resume`, `--record-timeseries` e métrica de regularidade
  `‖Δqdot‖/Δt`); validação no Gazebo seguindo
  [docs/ROTEIRO_VALIDACAO_GAZEBO.md](docs/ROTEIRO_VALIDACAO_GAZEBO.md).
  Resultados consolidados em
[docs/RESULTADOS_GAP_VS_EUCLIDIANO.md](docs/RESULTADOS_GAP_VS_EUCLIDIANO.md).

## Visão geral

O Gazebo Harmonic é a planta e a fonte de estado na simulação. No hardware, essas
funções são exercidas pelo `ur_robot_driver`. O UAIbot é usado somente para
cinemática e geometria; ele não cria uma segunda planta de simulação. MoveIt não
participa da arquitetura de controle.

```mermaid
flowchart TD
    C["Controlador nominal / CBF-QP"] --> A["Velocidades articulares"]
    A --> S["Gazebo + gz_ros2_control"]
    A --> R["UR real + ur_robot_driver"]
    U["UAIbot: cinemática e geometria"] --> C
    G["Largura da RG2/RG6"] --> S
    G --> R
```

### O que já está implementado

- ROS 2 Jazzy sobre Ubuntu 24.04 e Python 3.12;
- Gazebo Harmonic, RViz 2, `ros2_control` e `gz_ros2_control`;
- simulação parametrizada de manipuladores Universal Robots;
- OnRobot RG2/RG6 no RViz e no Gazebo, com backend real Modbus;
- interface comum da gripper em `/finger_width_controller/commands`;
- controle cartesiano nominal por DLS ou QP com OSQP 1.1.3;
- formulação de autocolisão `J_d qdot >= -gamma (d-d_safe)` integrada ao QP;
- CBF de fronteira do workspace com seis restrições cartesianas axis-aligned;
- CBF externa para o cilindro da mesa, aplicada aos volumes de colisão do robô;
- CBF externa prismática para o cubo, protegendo todos os volumes durante a
  aproximação e liberando os quatro volumes móveis da RG2 (C55--C58) somente na
  janela final de contato; palma, punho e braço continuam protegidos;
- tarefa física simulada de pick-and-place com comando da garra RG2;
- pose vertical com yaw fixo para alinhar os dedos às faces do cubo;
- métricas de manipulabilidade (`sigma_min`, condição e índice de Yoshikawa)
  registradas em cada amostra;
- witness points de autocolisão e marcadores da fronteira do workspace no RViz;
- witness points da mesa em `/cylinder_collision/witness_markers` no RViz;
- volume da mesa em `/table_collision/obstacle_marker` e volume visual da caixa
  em `/drop_box/obstacle_marker` no RViz;
- volume do cubo em `/cube_collision/obstacle_marker` e witness points em
  `/cube_collision/witness_markers` no RViz;
- pose real do modelo `manipulation_cube` publicada em
  `/model/manipulation_cube/pose`; o volume do cubo no RViz e a avaliacao da
  CBF acompanham o objeto capturado, com fallback para `cube_position` enquanto
  a pose dinamica ainda nao chegou;
- linhas de distancia separadas para autocolisao, mesa, cubo e fronteira mais
  proxima; a linha da caixa de deposito aparece somente durante o waypoint de
  colocacao, e e diagnostica, sem ser inserida no QP;
- TCP controlado em `gripper_tcp`, no centro dos dedos fechados;
- watchdogs, comando nulo em falhas e ensaios explicitamente armados;
- 19 primitivas visuais do modelo UAIbot corrigido, incluindo os oito volumes
  originais da RG2; as caixas e pontas laterais acompanham a cadeia física e o
  fechamento da garra;
- resultados experimentais em JSON com parâmetros, versões, seed e métricas.

### Escopo dos modelos

| Camada | Estado atual |
|---|---|
| Bringup ROS/Gazebo | `ur_type` é parametrizado; UR3e é o padrão |
| Gripper | RG2 consolidada; RG6 disponível para comparação |
| Adaptador cinemático UAIbot | UR3e implementado e validado |
| CBF de autocolisão | validada em simulação nos modos `monitor` e `enforce` |
| CBF de workspace | validada com limite inferior ajustado para a soltura |
| Volumes visuais para CBF | 11 primitivas do braço UR3e + 8 primitivas da RG2 |
| Hardware real | UR via `ur_robot_driver`; RG2 via driver OnRobot |

Modelos sem adaptador ou geometria explícita são recusados, em vez de receberem
parâmetros do UR3e silenciosamente.

## Início rápido

### 1. Obter o projeto

```bash
git clone https://github.com/cayoalmeida0/ur-task-space-cbf-ros2.git
cd ur-task-space-cbf-ros2
```

### 2. Preparar, construir e verificar

```bash
make init
make diagnose
make build
make check
```

O `make init` cria e migra `.env` automaticamente. Não é necessário editar o
arquivo para usar a configuração padrão (`UR_TYPE=ur3e`, `ONROBOT_TYPE=rg2` e
`IMAGE_TAG=0.2.0`). Valores locais como `ROBOT_IP` e `ROS_DOMAIN_ID` são
preservados.

### 3. Iniciar a simulação

```bash
make sim
```

Em outro terminal:

```bash
cd ~/ur-task-space-cbf-ros2
make shell
ros2 control list_controllers
```

O resultado esperado inclui estes controladores ativos:

```text
joint_state_broadcaster
forward_velocity_controller
onrobot_joint_position_controller
```

Consulte o [guia de instalação](docs/SETUP.md) se o build ou a interface gráfica
falhar. Compatibilidade com WSL 2, inclusive a limitação observada em redes que
bloqueiam TLS dentro de containers, também está documentada nesse guia.

## Testes funcionais principais

Com `make sim` ativo e após entrar com `make shell`, teste a RG2:

```bash
ros2 topic pub --once /finger_width_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.08]}"

ros2 topic pub --once /finger_width_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.02]}"
```

Para inspecionar o movimento dos volumes visuais em três juntas, mantenha
`make sim` ativo e execute no host, em um segundo terminal:

```bash
make test-cbf-motion
```

Os volumes ficam visíveis no RViz e ocultos no Gazebo por padrão:

```bash
make down
make sim CBF_VOLUMES_GAZEBO=false
```

Para executar o ensaio cartesiano QP:

```bash
ros2 launch ur_cbf_control cartesian_position.launch.py \
  ur_type:=ur3e \
  onrobot_type:=rg2 \
  controller_mode:=qp \
  experiment_id:=cartesian_qp_ur3e_001 \
execute_test:=true
```

### Ensaio de manipulação pick-and-place validado

Com a simulação ativa e após entrar no container com `make shell`:

```bash
ros2 launch ur_cbf_control cartesian_position.launch.py \
  ur_type:=ur3e \
  onrobot_type:=rg2 \
  task_type:=manipulation \
  trajectory_profile:=challenging \
  task_control_mode:=pose \
  orientation_target_mode:=vertical_yaw \
  manipulation_grasp_yaw:=0.0 \
  controller_mode:=qp \
  self_collision_cbf_mode:=enforce \
  workspace_cbf_mode:=enforce \
  cylinder_cbf_mode:=enforce \
  cube_cbf_mode:=enforce \
  cube_size:=0.04 \
  cube_safe_distance:=0.005 \
  cube_cbf_excluded_pairs:="['link_5_obj_4', 'link_5_obj_5', 'link_5_obj_6', 'link_5_obj_7']" \
  self_collision_witness_mode:=closest \
  cube_witness_mode:=closest \
  manipulation_object_frame:=base_link \
  cube_position:="[-0.35, 0.0, 0.17]" \
  drop_position:="[-0.30, 0.18]" \
  manipulation_home_mode:=initial \
  max_control_duration:=120.0 \
  max_wall_control_duration:=600.0 \
  experiment_id:=pick_place_equal_radius_fast_boundary02_001 \
  execute_test:=true
```

Para manter os volumes de colisão visíveis no RViz, mas ocultos no Gazebo:

```bash
CBF_VOLUMES=true CBF_VOLUMES_GAZEBO=false make sim
```

O ensaio registra três chegadas — cubo, caixa e HOME — no resultado experimental
em JSON no diretório `/workspace/results`. Ao chegar ao cubo a RG2 fecha; ao
chegar à caixa ela abre; o terceiro alvo retorna à pose HOME.

### Três cenários de teste

Os launchers abaixo iniciam a cena Gazebo e o controlador com os parâmetros
coerentes entre si. Cada execução tem somente `cubo -> caixa -> HOME`. Eles usam
`task_control_mode:=pose` e `orientation_target_mode:=vertical_yaw`, portanto a
garra mantém o eixo vertical e o yaw fixado em `0` rad, alinhado às faces do
cubo axis-aligned. A mesa é tratada como um cilindro de colisão com margem de
`0,01 m` e CBF em `enforce`; o cubo também é tratado como uma caixa axis-aligned
de `0,04 m`, com margem adicional de `0,005 m` e CBF em `enforce`. Os quatro
volumes móveis da RG2 permanecem protegidos durante a aproximação e só são
excluídos nos últimos `0,03 m` (`30 mm`) do alvo, para permitir o contato
intencional da pega; palma, punho e braço continuam protegidos. A altura do cubo é sempre
`table_height + cube_size/2`.

| Launcher | Mesa/cubo no `base_link` | Altura | Caixa no `base_link` |
|---|---:|---:|---:|
| `manipulation_scenario_01` | `[-0,35, 0,00]` | `0,15 m` | `[-0,30, 0,18]` |
| `manipulation_scenario_02` | `[-0,28, -0,20]` | `0,20 m` | `[-0,10, 0,33]` |
| `manipulation_scenario_03` | `[-0,18, 0,26]` | `0,25 m` | `[0,16, -0,27]` |

Com a imagem em execução, use um único cenário por vez:

```bash
ros2 launch ur_cbf_bringup manipulation_scenario_01.launch.py
ros2 launch ur_cbf_bringup manipulation_scenario_02.launch.py
ros2 launch ur_cbf_bringup manipulation_scenario_03.launch.py
```

Os resultados registram a menor singularidade `sigma_min` e o maior número de
condição observados. Nesta revisão a manipulabilidade é critério diagnóstico,
não uma restrição adicional do QP. A CBF do cilindro e a CBF prismática do cubo
protegem o caminho direto. O cubo continua sendo o alvo intencional da pega;
somente os quatro volumes móveis da RG2 podem estabelecer o contato final
permitido, depois da aproximação segura.

### Organização das linhas de distância no RViz

No modo padrão `closest`, o controlador publica uma linha para a relação mais
crítica de cada família ativa:

| Relação | Tópico | Semântica |
|---|---|---|
| Autocolisão | `/self_collision/witness_markers` | par de volumes do robô mais próximo |
| Mesa | `/cylinder_collision/witness_markers` | volume do robô até o cilindro da mesa |
| Cubo | `/cube_collision/witness_markers` | volume do robô até o cubo real |
| Fronteira | `/workspace/boundary_witness_markers` | superfície do proxy mais próximo até a face física ativa |
| Caixa | `/drop_box/witness_markers` | distância monitorada somente no waypoint da caixa |

Os modos `all` continuam disponíveis para autocolisão, mesa, cubo e caixa. A
caixa permanece `monitor-only`: ela é exibida e medida somente durante o
waypoint de colocação, mas não entra nas restrições do QP, permitindo que o
destino seja atingido. A linha da fronteira termina na superfície geométrica
real; a margem da CBF continua aparecendo numericamente como a diferença entre
`d_workspace_min` e `h_workspace_min`.
O marcador do cubo recebe a pose do Gazebo e também muda de orientação; por isso
ele acompanha a pega depois que o cubo deixa a posição inicial.

Para comparar com orientação 6D completamente fixa, use o launcher genérico e
`task_control_mode:=pose orientation_target_mode:=vertical_yaw
manipulation_grasp_yaw:=0.0`. Para a configuração posicional sem restrição
angular, use `task_control_mode:=position`.

### Diagnóstico do RobotModel no RViz

O display `RobotModel` utiliza o tópico `/robot_description` publicado pelo
`robot_state_publisher` e o frame fixo `base_link`. As configurações do RViz
usam durabilidade `Transient Local`, necessária para que a descrição seja
recebida mesmo quando o RViz inicia após o publicador.

Para verificar a publicação dentro do container:

```bash
ros2 topic info /robot_description -v
```

Deve existir um publicador associado ao `robot_state_publisher`. Após atualizar
o projeto, é necessário reconstruir o workspace e reiniciar a simulação para
carregar a configuração corrigida do RViz.

Os procedimentos completos, critérios de aprovação e convenções de frames estão
no [guia da simulação](docs/SIMULATION.md) e na
[documentação do pacote de controle](ur_cbf_ws/src/ur_cbf_control/README.md).

## Verificação antes de uma revisão

Dentro do container:

```bash
./scripts/check_system.sh
cd /workspace/ur_cbf_ws
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

O repositório também executa no GitHub uma verificação rápida de sintaxe,
metadados e testes unitários independentes do ROS. A validação completa continua
sendo a execução acima na imagem Docker, pois ela inclui os pacotes ROS, Xacro,
Gazebo e os launches instalados.

## Documentação

- [Instalação, configuração, build e diagnóstico](docs/SETUP.md)
- [Simulação, gripper, volumes visuais e ensaios](docs/SIMULATION.md)
- [Formulação e escopo da CBF de autocolisão](docs/SELF_COLLISION_CBF.md)
- [Preparação e segurança do robô real](docs/REAL_ROBOT.md)
- [Resultados comparativos UAIbot: Smooth Distance (GAP) vs Euclidiano (10+3)](docs/RESULTADOS_GAP_VS_EUCLIDIANO.md)
- [Roteiro de validação no Gazebo (UAIbot GAP e Euclidiano)](docs/ROTEIRO_VALIDACAO_GAZEBO.md)
- [Controle DLS/QP, proteções e metodologia](ur_cbf_ws/src/ur_cbf_control/README.md)
- [Como contribuir](CONTRIBUTING.md)
- [Histórico técnico de versões](VERSIONS.md)
- [Componentes e licenças de terceiros](THIRD_PARTY_NOTICES.md)

## Estrutura do repositório

```text
.
├── .github/workflows/       # verificação rápida no GitHub
├── docker/                  # imagem, Compose e entrypoint
├── docs/                    # guias de uso
├── requirements/            # dependências Python fixadas
├── scripts/                 # migração, diagnóstico e ensaios
└── ur_cbf_ws/src/
    ├── ur_cbf_bringup/      # simulação e backend real
    └── ur_cbf_control/      # controladores e experimentos
```

`.env`, `build/`, `install/`, `log/`, caches, ZIPs, artigos de referência e
resultados experimentais locais são deliberadamente excluídos do Git.

## Segurança e reprodutibilidade

Os ensaios de movimento são desarmados por padrão e publicam comando nulo quando
o estado ou a solução fica obsoleta. Mesmo assim, o backend real só deve ser
usado após seguir o [procedimento de segurança](docs/REAL_ROBOT.md), com área
livre, limites conservadores e parada de emergência acessível.

Cada experimento deve registrar a imagem Docker, modelo, parâmetros ROS/YAML,
seed e versão do código. O projeto é distribuído sob a licença
[Apache-2.0](LICENSE); componentes externos permanecem sob suas próprias
licenças.
