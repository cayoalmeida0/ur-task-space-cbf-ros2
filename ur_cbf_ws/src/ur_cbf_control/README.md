# `ur_cbf_control`

Pacote de controle seguro desenvolvido sobre a infraestrutura Docker `v0.2.0`.
Ele contem o ensaio da cadeia de velocidades articulares, a regulacao cartesiana
por DLS/QP e a primeira CBF cinemática de autocolisao.

## Protecoes do ensaio de pulso

- consulta a ordem das juntas no parametro `joints` do controlador;
- reordena `/joint_states` por nome;
- deriva a dimensao do comando da configuracao recebida;
- rejeita estados incompletos, duplicados, `NaN` ou infinitos;
- limita a velocidade solicitada;
- usa relogio monotonicamente crescente no watchdog;
- publica zero durante estabilizacao, parada, timeout e interrupcao;
- exige armamento explicito;
- recusa o ensaio quando `/gz_ros_control` nao esta presente.

## Compilacao e testes

Dentro do container de desenvolvimento:

```bash
cd /workspace/ur_cbf_ws
colcon build --symlink-install --packages-select ur_cbf_control
source install/setup.bash
colcon test --packages-select ur_cbf_control --event-handlers console_direct+
colcon test-result --verbose
```

## Ensaio monoarticular no Gazebo

Com `make sim` ativo em outro terminal:

```bash
ros2 launch ur_cbf_control joint_velocity_pulse.launch.py \
  target_joint:=shoulder_pan_joint \
  execute_test:=true
```

Parametros iniciais: `0.03 rad/s` durante `0.5 s`, limitados a `0.05 rad/s`. O
deslocamento esperado e aproximadamente `0.015 rad`. O ensaio e aprovado se o
movimento ocorrer no sentido comandado, dentro da tolerancia configurada, sem
deslocamento excessivo das demais juntas e com estado final valido.

O executavel nao deve ser usado com `make real`.

## Controlador cartesiano nominal

Para a posicao do efetuador `p`, referencia `p_d` e Jacobiano translacional `J_v`,
o modo de referencia DLS implementa:

```text
v = K_p (p_d - p)
qdot = J_v^T (J_v J_v^T + lambda^2 I)^-1 v
```

O modo QP minimiza:

```text
1/2 ||J_v qdot - v||^2 + 1/2 lambda^2 ||qdot||^2
```

sujeito a `-qdot_max <= qdot <= qdot_max`. Quando as restricoes estao inativas,
essa solucao coincide numericamente com DLS. O OSQP 1.1.3 reutiliza o workspace e
o warm start entre iteracoes; qualquer status diferente de `solved` ou
`solved inaccurate` causa comando nulo e reprova o ensaio.

O controlador tambem oferece controle de pose com o Jacobiano geometrico completo
`J = [J_v; J_omega]` (tres linhas lineares e tres angulares). Esse e o modo
padrao (`task_control_mode:=pose`): a orientacao observada na estabilizacao e
mantida durante os waypoints, evitando que a garra incline enquanto a posicao e
regulada. Para reproduzir somente o ensaio translacional legado, use
`task_control_mode:=position`.

O alvo angular pode ser mantido no estado inicial (`orientation_target_mode:=initial`)
ou definido por RPY no frame `base` com `orientation_target_mode:=rpy` e
`target_orientation_rpy:=[roll,pitch,yaw]`. O erro angular e calculado por uma
representacao vetorial de rotacao, sem singularidade de Euler no controlador.

Com `task_type:=manipulation`, o mesmo QP executa a sequencia física de
pick-and-place e publica a largura desejada em
`/finger_width_controller/commands`. A sequência possui exatamente três alvos:
`cubo`, `caixa` e `HOME`. O cubo é atingido diretamente, a garra fecha nesse
alvo, abre na caixa e retorna ao HOME com x/y da pose inicial e altura limitada
por `manipulation_home_height` (padrão `0,30 m`). Não há
waypoints explícitos de aproximação, elevação ou retração; as CBFs continuam
atuando durante todo o caminho. O modo `orientation_target_mode:=vertical_yaw`
com `task_control_mode:=pose` constrói uma orientação cujo eixo `z` do
`gripper_tcp` aponta para o piso e cujo yaw é fixado por
`manipulation_grasp_yaw`; para o cubo axis-aligned, `0` rad mantém os dedos
paralelos às faces e `pi/2` seleciona a orientação equivalente. A posição do
cubo é convertida diretamente em alvos cartesianos; não existe uma rotina de
pré-validação contra o workspace.

## CBF de workspace

O envelope axis-aligned visivel em `/workspace/boundary_markers` foi reduzido para
`x=[-0.45,0.45] m`, `y=[-0.55,0.55] m` e `z=[0.02,0.90] m`. O limite inferior
fica próximo ao piso para permitir a futura tarefa mesa--cubo, enquanto as
direcoes laterais deixam uma margem menor para o manipulador. As seis barreiras
do QP continuam formuladas na posição do TCP. Para a visualização, a linha em
`/workspace/boundary_witness_markers` parte da superfície do volume de colisão
mais próximo da face ativa e termina na face física do envelope; o log separa
`d_workspace_min` da distância volume-face `d_workspace_volume` e identifica
`workspace_volume`. Os modos `monitor` e `enforce` mantêm o mesmo significado
da CBF de autocolisao.

## Orientação, manipulabilidade e cilindro da cena

No modo `task_control_mode:=position`, o QP usa apenas `J_v` e a orientação é
livre. No modo `task_control_mode:=position_vertical`, o QP usa posição e as
duas componentes angulares que alteram o eixo `z` do TCP; a rotação em torno
desse eixo permanece livre. Isso é diferente do modo `pose`, que usa
`[J_v; J_omega]` e tenta manter uma orientação alvo fixa. A liberdade de yaw
não significa ausência de segurança: os limites articulares,
workspace, autocolisão e, quando ativada, a CBF do cilindro continuam no QP.

O controlador não usa atualmente um índice de manipulabilidade como objetivo ou
restrição. Ele registra, porém, `sigma_min(J)`, o número de condição e o índice
de Yoshikawa do Jacobiano da tarefa efetivamente controlada. O resumo fica em
`metrics.manipulability` e cada amostra contém o campo `manipulability`.

O cilindro da mesa é modelado como obstáculo vertical finito (`uaibot.Cylinder`).
As distâncias entre as 19 primitivas geométricas exatas do UR3e/RG2 (`Ball`,
`Cylinder` e `Box`) e o cilindro da mesa são avaliadas pelo backend UAIbot
(`Utils.compute_dist` com cache compartilhado e warm-start) e alimentam a CBF
`J_d qdot >= -gamma (d-d_safe)`. Use `cylinder_cbf_mode:=monitor` para observar
as distâncias e `enforce` para incluir as restrições no OSQP. Os parâmetros
`cylinder_position`, `cylinder_radius` e `cylinder_height` usam o mesmo frame
de `manipulation_object_frame` da cena; os witness points são publicados em
`/cylinder_collision/witness_markers`. Nos três launchers de manipulação essa
CBF já é `enforce`, com o cilindro coincidindo com a mesa. Os quatro volumes
laterais da RG2 também são atualizados com a largura comandada pela cadeia
cinemática das juntas físicas, portanto o obstáculo considera corretamente o
estado aberto antes da pega e fechado depois dela.

O cubo da tarefa utiliza o mesmo backend UAIbot, modelado como uma caixa
orientada (`uaibot.Box`) de dimensões `cube_size` no frame DH `base` (incluindo
a orientação quaternária dinâmica publicada pelo Gazebo). Use
`cube_cbf_mode:=monitor` para registrar a aproximação e `cube_cbf_mode:=enforce`
para inserir as restrições no OSQP. A caixa física e a margem adicional
`cube_safe_distance` aparecem no RViz em `/cube_collision/obstacle_marker`; os
witness points são publicados em `/cube_collision/witness_markers`.

O volume da mesa também é publicado no RViz em
`/table_collision/obstacle_marker`; a caixa aberta de deposito aparece como
volume visual em `/drop_box/obstacle_marker`. Esses dois marcadores são
independentes do modo da CBF e usam o frame configurado para a cena. A pose
dinamica do cubo chega em `/model/manipulation_cube/pose`; o marcador e a CBF
usam essa pose depois da captura e voltam a `cube_position` se o topico ficar
temporariamente sem dados.

O controlador publica uma linha witness para cada relacao de seguranca ativa:
autocolisao em `/self_collision/witness_markers`, mesa em
`/cylinder_collision/witness_markers`, cubo em
`/cube_collision/witness_markers`, caixa em
`/drop_box/witness_markers` e boundary em
`/workspace/boundary_witness_markers`. Para autocolisao e obstaculos, cada linha
liga os pontos testemunha reais calculados pelo UAIbot sobre a superficie exata
da primitiva robotica e do obstaculo (mesa, cubo ou caixa). A boundary liga o
proxy mais proximo a face fisica ativa do envelope. A margem de seguranca
permanece somente nas barreiras CBF; para workspace, o QP ainda atua sobre a
posicao do TCP. O log inclui o nome do proxy da boundary e sua distancia
assinada. A distancia da caixa e monitor-only, publicada somente no waypoint de
colocacao, e nao entra no QP.

Por padrão, `link_5_obj_4` a `link_5_obj_7` — os quatro volumes móveis das
falanges e pontas da RG2 — são os pares que podem ser excluídos da CBF do cubo.
Essa exclusão fica desativada durante toda a aproximação e é liberada somente
quando o erro de posição do TCP para o alvo fica abaixo de
`cube_cbf_contact_activation_distance` (padrão `0,03 m`). A palma, os punhos e
o braço continuam sujeitos à restrição. A lista pode ser alterada por
`cube_cbf_excluded_pairs` quando outra ferramenta ou estratégia de contato for
avaliada.

## CBF de autocolisao

Para cada par nao adjacente, a barreira e `h(q) = d(q) - d_safe`. Como o
comando e velocidade articular, a restricao entra diretamente no QP:

```text
J_d(q) qdot >= -gamma (d(q) - d_safe)
```

Use `self_collision_cbf_mode:=monitor` para calcular e registrar a distancia
minima sem alterar o comando. `enforce` acrescenta todas as linhas ao OSQP e so
e aceito com `controller_mode:=qp`; `off` e o padrao. O projeto preserva a
estrutura das 13 primitivas do braco da fabrica UAIbot, aplica os ajustes
geometricos validados no RViz e preserva os oito objetos originais do elo final
da RG2: C51/C52, esfera, tres caixas e dois cilindros.
A mesma lista corrigida e aplicada a `link.col_objects` e exibida pelo Xacro.
Como o `compute_dist_auto` Python do UAIbot 1.2.7 possui uma incompatibilidade
de desempacotamento, o avaliador do projeto chama `Utils.compute_dist`
diretamente para os mesmos pares nao adjacentes. Os modos `monitor` e `enforce`
sao recusados para combinacoes diferentes de `ur3e + rg2`. Consulte
[`docs/SELF_COLLISION_CBF.md`](../../../docs/SELF_COLLISION_CBF.md) antes de
ativar a restricao.

Os três launchers de cenário usam `task_control_mode:=pose` e
`orientation_target_mode:=vertical_yaw`, com `manipulation_grasp_yaw:=0.0`.
Assim, o eixo z permanece vertical e os dedos ficam paralelos às faces do cubo
axis-aligned; `manipulation_grasp_yaw:=pi/2` seleciona a orientação equivalente
das faces ortogonais.

Os witness points podem ser exibidos no RViz pelo topico
`/self_collision/witness_markers`. Use `self_collision_witness_mode:=closest`
para mostrar apenas o par critico, `all` para todos os pares avaliados ou `off`
para ocultar e limpar os marcadores.

O UAIbot 1.2.7 fornece `p` e `J_v`. O vetor `q` vem exclusivamente de
`/joint_states`, cuja ordem e convertida explicitamente para a ordem configurada
do modelo. A saida e convertida novamente para a ordem consultada no parametro
`joints` do `forward_velocity_controller`.

Protecoes adicionais:

- referencia relativa ao estado estabilizado, inicialmente `10 mm` em `z`;
- limitacao da norma da velocidade cartesiana;
- saturacao simetrica no modo DLS e limites internos ao otimizador no modo QP;
- inversa amortecida para manter solucao finita em singularidades;
- watchdog baseado no instante monotonicamente crescente de recepcao do estado;
- comando nulo durante espera, estabilizacao, parada e falhas;
- armamento explicito e bloqueio quando `/gz_ros_control` esta ausente;
- identificador, seed, versoes e parametros registrados no resultado do ensaio;
- rejeicao explicita de modelos sem adaptador cinetico UAIbot.

O tempo maximo de regulacao e `30 s` no relogio ROS/Gazebo. O watchdog de estado
continua usando relogio monotonicamente crescente, e um limite separado de `180 s`
reais encerra o ensaio em caso de lentidao extrema. Assim, a dinamica simulada nao
e interrompida apenas porque o fator de tempo real esta abaixo de um.

Com `make sim` ativo em outro terminal:

```bash
ros2 launch ur_cbf_control cartesian_position.launch.py \
  ur_type:=ur3e \
  onrobot_type:=rg2 \
  controller_mode:=qp \
  experiment_id:=cartesian_qp_ur3e_001 \
  execute_test:=true
```

Primeiro ensaio de geometria, sem modificar o comando do QP:

```bash
ros2 launch ur_cbf_control cartesian_position.launch.py \
  ur_type:=ur3e \
  onrobot_type:=rg2 \
  controller_mode:=qp \
  self_collision_cbf_mode:=monitor \
  experiment_id:=self_collision_monitor_ur3e_001 \
  execute_test:=true
```

Referencia DLS comparavel:

```bash
ros2 launch ur_cbf_control cartesian_position.launch.py \
  ur_type:=ur3e \
  onrobot_type:=rg2 \
  controller_mode:=dls \
  experiment_id:=cartesian_dls_ur3e_001 \
  execute_test:=true
```

O terminal informa `t_sim`, `t_real` e `RTF`. Ao finalizar, o diretorio
`/workspace/results` recebe um JSON com o resumo e a serie temporal completa. No
modo QP, o registro inclui status, iteracoes, tempos, residuos, limites ativos e
violacao numerica maxima das restricoes:

```bash
ls -1t /workspace/results/*.json | head -n 1
```

Cada nova execucao usa uma referencia relativa de `10 mm` a partir de sua propria
posicao inicial; portanto, repetir o comando cria um novo alvo, em vez de retomar
o alvo absoluto da execucao anterior.

Os parametros estao em `config/cartesian_position.yaml`. O ponto controlado e
`gripper_tcp`, localizado no centro dos dedos fechados. A transformacao rigida
do ultimo frame DH, equivalente a `tool0`, e selecionada por `onrobot_type`: RG2
usa translacao `[0.0, 0.0, 0.218] m` e RG6 usa `[0.0, 0.0, 0.268] m`; ambas usam
RPY `[0.0, 0.0, -pi/2]`, coerente com a montagem descrita no Xacro.

Para comparar o modelo com TF, use `base -> gripper_tcp`. O frame industrial
`base`, adotado pela convencao DH, difere do frame visual `base_link` por uma
rotacao de `pi` em `z`. O adaptador tambem corrige de forma versionada o quinto
parametro DH do UAIbot 1.2.7, de `0.10535 m` para o valor oficial `0.08535 m`.
Essa correcao atua antes do calculo de posicao e Jacobiano; o TCP da RG2 permanece
em `0.218 m`. Valores inesperados da dependencia interrompem a execucao, e toda
correcao aplicada e registrada no JSON experimental de esquema `1.3`.
O modo efetivo do UAIbot e `python`, garantindo que o DH e o TCP corrigidos nao
sejam substituidos por uma copia C++ criada anteriormente pela dependencia.

Na tarefa `manipulation`, as posicoes de `cube_position` e `drop_position`
referem-se por padrao ao frame visual `base_link` da cena Gazebo. Como o
controlador opera no frame DH `base`, o ensaio converte automaticamente X e Y
para os sinais opostos antes de construir os waypoints. Para fornecer
coordenadas ja expressas no frame DH, use `manipulation_object_frame:=base`.
Os parametros tambem podem ser sobrescritos no proprio launch:

```bash
cube_position:="[-0.35,0.0,0.17]" \
drop_position:="[-0.30,0.18]" \
manipulation_object_frame:=base_link
```

O cilindro fino `C52` do ultimo elo (`link_5_obj_1`) permanece disponivel para
visualizacao, mas suas combinacoes de distancia sao excluidas por configuracao
quando a geometria causa uma restricao artificial durante a aproximacao.

Na tarefa de manipulacao, `manipulation_home_mode:=initial` usa como terceiro
alvo x/y da pose capturada após a estabilização, limitando z por
`manipulation_home_height` (padrão `0,30 m`). Para uma HOME cartesiana explícita,
use `manipulation_home_mode:=fixed` e forneça
`manipulation_home_position:=[x,y,z]` no frame `base`. Os parâmetros
`manipulation_approach_height`, `manipulation_lift_height`,
`manipulation_drop_approach_height` e `manipulation_retract_height` permanecem
aceitos por compatibilidade, mas não criam mais waypoints.

Esta revisao suporta o UR3e no adaptador UAIbot. Modelos adicionais devem declarar
sua fabrica e a ordem de juntas correspondente; a execucao e recusada se o modelo
nao estiver implementado.

## Matriz de cenarios de robustez

O modulo Python puro `ur_cbf_control.scenario_matrix` (testavel sem ROS/Gazebo)
gera uma grade deterministica de cenarios de manipulacao variando posicao do
cubo (`x`, `y`), altura da mesa/cilindro (`cylinder_height`), yaw de pega
(`manipulation_grasp_yaw`) e posicao de deposito (`drop_position`), alem de
casos de borda do workspace. Cada cenario e validado antes de ser emitido:

- cubo e deposito dentro de `workspace_bounds` com `workspace_safe_margin` (no
  frame DH `base`, convertendo automaticamente `base_link` -> `base`);
- cubo e deposito dentro da faixa radial alcancavel (`min_radial_distance` a
  `max_radial_distance`) e separados entre si sem colisao mesa/caixa;
- alturas coerentes (`cube_z = cylinder_height + cube_size/2`,
  `manipulation_release_height` acima do topo da caixa de deposito e
  `manipulation_home_height >= max(cube_z, manipulation_release_height)`).

Combinacoes invalidas sao rejeitadas com `ScenarioValidationError`.

Para listar ou inspecionar cenarios sem iniciar o ROS:

```bash
python3 -m ur_cbf_control.scenario_matrix --list
python3 -m ur_cbf_control.scenario_matrix --scenario 0 --format json
python3 -m ur_cbf_control.scenario_matrix --scenario 0 --format sim-args
```

Para executar um cenario da matriz por indice (0-based) ou por `scenario_id`
com o launcher generico (sem alterar `manipulation_scenario_01/02/03`):

```bash
ros2 launch ur_cbf_control manipulation_matrix.launch.py scenario:=0
ros2 launch ur_cbf_control manipulation_matrix.launch.py \
  scenario:=manipulation_matrix_048_edge_xmin_h150_yawp000
```

## Perfil de velocidade e transicao (opt-in)

Por padrao, `position_gains=[1.0, 1.0, 1.0]`, `position_tolerance=0.001 m`,
`settle_duration=0.5 s` e `success_hold_duration=0.5 s` preservam integralmente
o comportamento validado dos ensaios anteriores. Como `v = K_p e` com `K_p = 1`
so satura o teto de `0.08 m/s` quando `||e|| > 0.08 m`, gerando uma cauda
exponencial longa ate `1 mm` somada a holds de `0.5 s` em cada waypoint, o
controlador oferece parametros opt-in (em `config/cartesian_position.yaml`,
`cartesian_position.launch.py` e `manipulation_matrix.launch.py`):

- `challenging_position_gains` (padrao `[0.0, 0.0, 0.0]`): quando configurado
  com tres valores positivos (ex.: `[3.0, 3.0, 3.0]`), substitui
  `position_gains` nos ensaios com `trajectory_profile:=challenging` ou
  `task_type:=manipulation`, mantendo a saturacao em `complex_max_cartesian_speed`
  e todas as CBFs ativas. `[0.0, 0.0, 0.0]` herda `position_gains`.
- `intermediate_waypoint_tolerance` (padrao `0.0`): tolerancia de transicao
  (em metros, `>= position_tolerance`) usada somente nos waypoints
  intermediarios (ex.: `0.005 m`), incluindo o limiar de deriva em
  `Phase.HOLDING` (`2 * tolerancia_ativa`). O alvo final preserva sempre
  `position_tolerance`. `0.0` herda `position_tolerance`.
- `intermediate_hold_duration` (padrao `-1.0`): duracao do hold (em segundos,
  `>= 0.0`, aceitando `0.0` para transicao imediata ou valores reduzidos como
  `0.15 s`) nos waypoints intermediarios. O alvo final mantem
  `success_hold_duration`. `-1.0` herda `success_hold_duration`.
- `success_hold_duration` (padrao `0.5`) e `settle_duration` (padrao `0.5`):
  agora tambem expostos como launch arguments para ajuste de holds finais e
  estabilizacao inicial.
- `max_angular_speed` (padrao `0.0`): limite angular separado (rad/s) na
  saturacao `[v; omega]` (`0.0` preserva saturacao combinada).
- `manipulation_home_orientation_mode` (padrao `target`): seleciona `target`,
  `initial` ou `position_only` no retorno ao HOME.
- `orientation_error_mode` (padrao `vee`): seleciona `vee` ou `log` (mapa
  logaritmico em SO(3)).
- `grasp_yaw_symmetry_pi` (padrao `false`): para garras paralelas simetricas
  de dois dedos (RG2/RG6), escolhe entre `manipulation_grasp_yaw` e `yaw + pi`
  o ramo com menor distancia geodesica a partir da pose inicial (evitando a
  dobra antipodal de ~180 deg em `yaw=+pi/2`).
- `require_cube_verification` (padrao `false`): opt-in que valida o resultado
  fisico da manipulacao pela pose observada do cubo (`/model/manipulation_cube/pose`
  no Gazebo ou pose cinematica no harness headless) por meio de tres criterios
  em `ur_cbf_control.cube_verification`:
  1. `lifted_from_table` (elevacao >= `cube_verification_min_lift_elevation`,
     padrao `0.010 m`, e saida horizontal do cilindro);
  2. `tracked_tcp_during_transport` (distancia maxima TCP-cubo <=
     `cube_verification_transport_tcp_tolerance`, padrao `0.030 m`);
  3. `released_in_drop_box` (erro XY final <= `0.010 m`, contencao interna,
     apoio na base da caixa e estabilidade >= `1.0 s` com deslocamento <= `0.002 m`).
  O bloco `cube_verification` e sempre registrado no JSON experimental em tarefas
  de manipulacao; quando `require_cube_verification:=true`, uma reprovacao fisica
  falha o ensaio mesmo que os waypoints cinematicos tenham convergido.
- `distance_backend` (padrao e unico valor aceito: `uaibot`): seleciona o
  backend exclusivo de distancias UAIbot (`Utils.compute_dist` sobre primitivas
  exatas com cache compartilhado de `jac_geo`, primitivas sincronizadas com a
  largura da RG2 e warm-start). O antigo backend `analytic` (esfera envolvente)
  foi removido e solicita-lo produz erro explicito.
  Parametros de controle de suavizacao (Smooth Distance GAP vs Euclidiano):
  - `uaibot_distance_mode` (`auto|c++|python`, padrao `auto`): seleciona C++
    quando `CPP_SO_FOUND=1` (ou fallback `python` Euclidiano).
  - `uaibot_distance_h` (padrao `0.001 m`) e `uaibot_distance_eps` (padrao
    `0.0005 m`): com `h > 0, eps > 0` ativa distancia diferenciavel suavizada
    (GAP); com `h = 0.0, eps = 0.0` avalia distancia Euclidiana exata entre
    primitivas.
  - `uaibot_distance_tolerance` (`0.0005 m`), `uaibot_distance_max_iterations`
    (`20`) e `self_collision_distance_mode` (`auto|c++|python`, padrao `auto`).

Todos os parametros configurados e efetivos (incluindo o bloco
`parameters.velocity_profile`, `tolerance_m` e `hold_duration_s` em
`trajectory.arrivals`) sao gravados no JSON experimental para reprodutibilidade.

Exemplo de ativacao opt-in em um cenario da matriz:

```bash
ros2 launch ur_cbf_control manipulation_matrix.launch.py \
  scenario:=0 \
  challenging_position_gains:="[3.0, 3.0, 3.0]" \
  intermediate_waypoint_tolerance:=0.005 \
  intermediate_hold_duration:=0.15 \
  success_hold_duration:=0.25 \
  settle_duration:=0.25
```

## Referencias metodologicas

- WAMPLER, C. W. *Manipulator inverse kinematic solutions based on vector
  formulations and damped least-squares methods*. IEEE Transactions on Systems,
  Man, and Cybernetics, 1986. DOI: https://doi.org/10.1109/TSMC.1986.289285.
- STELLATO, B. et al. *OSQP: an operator splitting solver for quadratic programs*.
  Mathematical Programming Computation, 2020.
  DOI: https://doi.org/10.1007/s12532-020-00179-2.
- AMES, A. D. et al. *Control barrier function based quadratic programs for
  safety critical systems*. IEEE Transactions on Automatic Control, 2017.
  DOI: https://doi.org/10.1109/TAC.2016.2638961.
