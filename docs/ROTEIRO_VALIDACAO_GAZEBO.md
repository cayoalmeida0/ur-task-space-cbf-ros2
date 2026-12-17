# Roteiro de validacao no Gazebo — backend UAIbot (GAP vs Euclidiano)

Objetivo: reproduzir no Gazebo (UR3e + RG2) o cenario `robust_01_front_base`
com o backend padrao e exclusivo UAIbot (primitivas geometricas exatas) nos dois
modos comparados pela dissertacao:

- **Smooth Distance LIGADA (GAP, padrao):** `uaibot_distance_h:=0.001`,
  `uaibot_distance_eps:=0.0005`;
- **Smooth Distance DESLIGADA (Euclidiano exato):** `uaibot_distance_h:=0.0`,
  `uaibot_distance_eps:=0.0`.

Inclui `require_cube_verification:=true` com pose dinamica real do cubo
(`cube_verification_require_live_pose: true` ja e o padrao em
`config/cartesian_position.yaml`). Os resultados headless pareados estao em
[`docs/RESULTADOS_GAP_VS_EUCLIDIANO.md`](RESULTADOS_GAP_VS_EUCLIDIANO.md).

## Pre-requisito

Estar na branch `feature/distancias-diferenciaveis` (com o workspace reconstruido
via `make build` dentro do container). O backend `analytic` foi removido; passar
`distance_backend:=analytic` interrompe o lancamento com erro explicito.

## Passo 1 — subir a simulacao (terminal 1, no host)

```bash
make sim
```

A cena padrao de `simulation.launch.py` ja coincide com a geometria do
`robust_01_front_base`: mesa/cubo em `[-0.35, 0.0]` (`base_link`), altura da
mesa `0.15 m`, caixa em `[-0.30, 0.18]`. Aguardar Gazebo, RViz e os
controladores subirem antes do passo 2.

## Passo 2A — executar o ensaio com Smooth Distance LIGADA (GAP)

```bash
make shell
```

Dentro do container:

```bash
ros2 launch ur_cbf_control cartesian_position.launch.py \
  ur_type:=ur3e \
  onrobot_type:=rg2 \
  execute_test:=true \
  task_type:=manipulation \
  trajectory_profile:=challenging \
  task_control_mode:=pose \
  orientation_target_mode:=vertical_yaw \
  manipulation_grasp_yaw:=0.0 \
  manipulation_home_mode:=initial \
  manipulation_home_height:=0.30 \
  manipulation_object_frame:=base_link \
  cube_position:="[-0.35, 0.0, 0.17]" \
  drop_position:="[-0.30, 0.18]" \
  cylinder_position:="[-0.35, 0.0]" \
  cylinder_radius:=0.08 \
  cylinder_height:=0.15 \
  cylinder_safe_distance:=0.01 \
  cube_size:=0.04 \
  cube_cbf_mode:=enforce \
  cube_safe_distance:=0.005 \
  cube_cbf_gain:=5.0 \
  cube_cbf_contact_activation_distance:=0.06 \
  cube_cbf_excluded_pairs:="['link_5_obj_4', 'link_5_obj_5', 'link_5_obj_6', 'link_5_obj_7']" \
  cube_witness_mode:=closest \
  self_collision_cbf_mode:=enforce \
  workspace_cbf_mode:=enforce \
  cylinder_cbf_mode:=enforce \
  distance_backend:=uaibot \
  self_collision_distance_mode:=auto \
  uaibot_distance_mode:=auto \
  uaibot_distance_h:=0.001 \
  uaibot_distance_eps:=0.0005 \
  challenging_position_gains:="[3.0, 3.0, 3.0]" \
  max_angular_speed:=0.25 \
  orientation_error_mode:=log \
  grasp_yaw_symmetry_pi:=true \
  manipulation_home_orientation_mode:=position_only \
  intermediate_waypoint_tolerance:=0.002 \
  intermediate_hold_duration:=0.15 \
  require_cube_verification:=true \
  experiment_id:=gazebo_robust01_uaibot_gap_001
```

## Passo 2B — executar o ensaio pareado com Smooth Distance DESLIGADA (Euclidiano)

Reinicie `make sim` (para o cubo retornar a mesa na pose inicial) e execute o
mesmo comando alterando apenas os tres argumentos abaixo:

```bash
  uaibot_distance_h:=0.0 \
  uaibot_distance_eps:=0.0 \
  experiment_id:=gazebo_robust01_uaibot_euclidean_001
```

## Observacao sobre elevacao fisica (`lifted_from_table`) sem esfera envolvente

Sem a inflacao artificial da esfera envolvente (e sem waypoint intermediario de
elevacao), com `cylinder_safe_distance:=0.01 m` a recuperacao da CBF da mesa
eleva o cubo em cerca de `6,5–7,3 mm` (suficiente para sair horizontalmente da
mesa sem colidir, porem abaixo do limiar padrao de `10,0 mm` de
`cube_verification_min_lift_elevation`).

Para aprovacao fisica estrita com `require_cube_verification:=true` em ensaios
sem waypoint intermediario de elevacao, escolha e declare uma das duas opcoes:
- elevar `cylinder_safe_distance:=0.015` (garante folga fisica de `15 mm` e
  elevacao `> 11 mm`), ou
- ajustar `cube_verification_min_lift_elevation` no YAML para `0.005` m.

## O que conferir no resultado

- JSON experimental em `/workspace/results` (nome derivado do
  `experiment_id`): sucesso cinematico nos 3 waypoints (cubo, caixa, HOME) e
  `parameters.distance_backend == "uaibot"`, `uaibot_distance_h` e
  `uaibot_distance_eps` coerentes com o modo ensaiado.
- Bloco `cube_verification` com os tres criterios: `lifted_from_table`,
  `tracked_tcp_during_transport` e `released_in_drop_box`. Com
  `require_cube_verification:=true`, qualquer criterio reprovado falha o ensaio
  mesmo com convergencia cinematica.
- Witness points no RViz (autocolisao, mesa, cubo, fronteira e caixa) tocando
  as superficies exatas das 19 primitivas do UR3e/RG2 sem jitter.

## Armadilhas conhecidas

- Nao usar `manipulation_matrix.launch.py scenario:=robust_01_front_base`:
  esse launcher resolve apenas a grade `manipulation_matrix_*` (indices
  0..53); os cenarios curados `robust_*` nao estao nessa lista e o lancamento
  falha com `ScenarioValidationError`. Alem disso, ele so lanca o controlador:
  a cena do Gazebo precisaria ser ajustada manualmente para a geometria do
  cenario escolhido.
- Nao combinar `make sim` com
  `ros2 launch ur_cbf_bringup manipulation_scenario_01.launch.py`: esse
  launcher ja sobe a propria simulacao e o controlador com argumentos fixos;
  argumentos extras passados a ele nao sao propagados ao controlador.
- Um ensaio por vez, com a simulacao recem-iniciada: o cubo precisa comecar
  sobre a mesa na pose inicial da cena.
