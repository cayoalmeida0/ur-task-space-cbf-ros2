# Roteiro de validacao no Gazebo — configuracao opt-in consolidada

Objetivo: reproduzir no Gazebo (UR3e + RG2) o cenario `robust_01_front_base`
com a configuracao opt-in validada no harness headless (benchmark 10+3 e
verificacao fisica do cubo 3+2, ver `docs/ROBUSTEZ_VELOCIDADE_BENCHMARK.md`),
incluindo `require_cube_verification:=true` com pose dinamica real do cubo
(`cube_verification_require_live_pose: true` ja e o padrao em
`config/cartesian_position.yaml`).

## Pre-requisito

Estar na branch `feature/robustez-velocidade` com os commits locais desta
sessao. Sem essa branch, os argumentos opt-in abaixo nao existem no launcher.

## Passo 1 — subir a simulacao (terminal 1, no host)

```bash
make sim
```

A cena padrao de `simulation.launch.py` ja coincide com a geometria do
`robust_01_front_base`: mesa/cubo em `[-0.35, 0.0]` (`base_link`), altura da
mesa `0.15 m`, caixa em `[-0.30, 0.18]`. Aguardar Gazebo, RViz e os
controladores subirem antes do passo 2.

## Passo 2 — executar o ensaio (terminal 2, no host)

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
  challenging_position_gains:="[3.0, 3.0, 3.0]" \
  max_angular_speed:=0.25 \
  orientation_error_mode:=log \
  grasp_yaw_symmetry_pi:=true \
  manipulation_home_orientation_mode:=position_only \
  intermediate_waypoint_tolerance:=0.002 \
  intermediate_hold_duration:=0.15 \
  require_cube_verification:=true \
  experiment_id:=gazebo_robust01_optin_001
```

Os sete argumentos opt-in (`challenging_position_gains` ate
`require_cube_verification`) sao exatamente os da configuracao consolidada do
benchmark headless; todo o restante reproduz a geometria e os modos do
`manipulation_scenario_01`.

## O que conferir no resultado

- JSON experimental em `/workspace/results` (nome derivado do
  `experiment_id`): sucesso cinematico nos 3 waypoints (cubo, caixa, HOME).
- Bloco `cube_verification` com os tres criterios em PASS:
  `lifted_from_table`, `tracked_tcp_during_transport` e
  `released_in_drop_box`. Com `require_cube_verification:=true`, qualquer
  criterio reprovado falha o ensaio mesmo com convergencia cinematica.
- Referencia headless do mesmo cenario: `t_sim = 30.20 s`, erro XY final do
  cubo `0.135 mm`. No Gazebo os tempos e erros serao diferentes (dinamica e
  contato reais); a comparacao valida e qualitativa, nao numerica.

## Armadilhas conhecidas

- Nao usar `manipulation_matrix.launch.py scenario:=robust_01_front_base`:
  esse launcher resolve apenas a grade `manipulation_matrix_*` (indices
  0..53); os cenarios curados `robust_*` nao estao nessa lista e o lancamento
  falha com `ScenarioValidationError`. Alem disso, ele so lanca o controlador:
  a cena do Gazebo precisaria ser ajustada manualmente para a geometria do
  cenario escolhido.
- Nao combinar `make sim` com
  `ros2 launch ur_cbf_bringup manipulation_scenario_01.launch.py`: esse
  launcher ja sobe a propria simulacao e o controlador com argumentos fixos
  (defaults, sem os opt-ins); argumentos extras passados a ele nao sao
  propagados ao controlador.
- Um ensaio por vez, com a simulacao recem-iniciada: o cubo precisa comecar
  sobre a mesa na pose inicial da cena.
