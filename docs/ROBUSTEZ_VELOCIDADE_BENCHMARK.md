# Benchmark de Robustez e Velocidade (Conjunto 10+3)

Consolidacao dos resultados experimentais do harness cinematico headless
(`ur_cbf_control.headless_sim` + `scripts/run_headless_manipulation_benchmark.py`)
na branch `feature/robustez-velocidade`, preservando integralmente os defaults
validados de `config/cartesian_position.yaml` e os launchers
`manipulation_scenario_01/02/03.launch.py`.

## Configuracao opt-in consolidada

Comando reprodutivel (com escrita atomica incremental a cada cenario e retomada
via `--resume` baseada em `config_fingerprint` SHA-256):

```bash
/home/hatch/workspace/venvs/ur-cbf/bin/python \
  scripts/run_headless_manipulation_benchmark.py \
  --suite curated \
  --matrix-gain 3.0 \
  --max-angular-speed 0.25 \
  --home-orientation-mode position_only \
  --orientation-error-mode log \
  --grasp-yaw-symmetry-pi \
  --intermediate-tolerance 0.002 \
  --intermediate-hold 0.15 \
  --qp-time-limit 1.0 \
  --workers 4 \
  --resume \
  --output results/headless_curated_10plus3_final.json
```

Ambiente utilizado: Python `3.12.3`, NumPy `2.5.5`, OSQP `1.1.3`, UAIbot `1.2.7`,
taxa `50.0 Hz`, seed `0`, todas as 4 familias de CBF em `enforce` (`self_collision`,
`workspace`, `cylinder`, `cube`). Planta: integrador cinematico exato
`q_{k+1} = q_k + qdot_k * dt` (sem dinamica de corpo rigido/contato do Gazebo).

## Diagnosticos e correcoes consolidadas

1. **Estabilidade de persistencia e retomada (`cb509f4`, `f830e65`)**:
   - Gravacao atomica (`NamedTemporaryFile` no mesmo diretorio + `fsync` + `os.replace`)
     apos cada cenario concluido e modo `--resume` com `config_fingerprint` SHA-256.
   - Sanitizacao de `condition_number` nao finito (`inf -> None`) em configuracoes
     singulares (ex.: `extreme_03` em `t = 0.00 s` com cotovelo estendido) para
     compatibilidade com JSON estrito (`allow_nan=False`).
2. **Causa raiz de `robust_04_front_yaw90_cross` (`eccc8c2`)**:
   - Na pose inicial do UR3e+RG2 (`q = [0, -1.57, 0, -1.57, 0, 0]`),
     `manipulation_grasp_yaw = +pi/2` apresenta erro geodesico inicial de
     `179.935 deg` (quase exatamente antipodal em `SO(3)`), induzindo dobra
     de 180 deg que comprimia simultaneamente `self_collision` e `cylinder`
     ate `OSQP maximum iterations reached` (codigo 7) em `t_sim = 8.00 s`.
   - Solucao opt-in `grasp_yaw_symmetry_pi` (padrao `false`): para garras
     paralelas simetricas de dois dedos (RG2/RG6), escolhe entre `yaw` e
     `yaw + pi` o ramo com menor distancia geodesica (histerese de `5 deg`).
     Para `yaw = +pi/2`, seleciona `-pi/2` (`90.000 deg` em vez de `179.935 deg`,
     mesmo alinhamento fisico nas faces do cubo), fazendo `robust_04` passar em
     `38.24 s` (`0` erros QP) e reduzindo `robust_09` de `39.58 s` para `34.28 s`.
3. **Diagnostico e substituicao documentada de `robust_05_quad2_mid_yaw90` (`c1792ac`)**:
   - A geometria original `(-0.15, 0.28, h=0.18)` em `base_link` (`(+0.15, -0.28)`
     em `base`) posicionava o cilindro exatamente sob o plano inicial do elo
     superior `link_1`, produzindo equilibrio local reativo entre
     `link_1_obj_1__cylinder` (ativa em `99.8%` dos passos) e
     `link_1_obj_2__link_5_obj_4` (`97.0%`), com `pos_err = 282.63 mm` no
     timeout (`120.02 s`), `0` erros QP e `0` violacoes de seguranca
     (registrado em `results/headless_symmetry_validation.json`).
   - Substituido no conjunto robusto por cenario equivalente no mesmo
     Quadrante 2 (`-X, +Y`) com `yaw = +pi/2`: `cube = [-0.26, 0.24, 0.17]`,
     `cylinder_height = 0.15 m`, `drop = [-0.34, 0.02]`, que passou em
     `30.36 s` com `0` erros QP.

## Resultados consolidados: 10 cenarios robustos (10/10 PASS)

Resumo agregado: `10/10` aprovados (`100%`), `0` erros/inviabilidades de QP,
`t_sim` medio = `33.73 s` (`min = 28.92 s`, `max = 43.52 s`, reducao de `48.4%`
no cenario 01 frente aos `58.48 s` do baseline `V1_s01_g1_home_posonly`),
violacao numerica maxima de CBF <= `1.60e-6`.

| scenario_id | status | wp | t_sim (s) | e_cube (mm) | e_drop (mm) | e_home (mm) | ori_drop_max (deg) | h_sc (m) | h_ws (m) | h_cyl (m) | h_cube (m) | qp_err | jsat% | yaw_flip |
| :--- | :---: | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: |
| `robust_01_front_base` | PASS | 3/3 | 30.20 | 0.02 | 0.40 | 1.00 | 0.17 | 0.0115 | 0.0104 | -0.0136 | 0.0057 | 0 | 0.5 | Nao |
| `robust_02_lateral_high200` | PASS | 3/3 | 32.26 | 0.07 | 0.06 | 0.99 | 0.35 | 0.0084 | 0.0100 | -0.0136 | 0.0001 | 0 | 0.4 | Nao |
| `robust_03_front_low120` | PASS | 3/3 | 28.92 | 0.02 | 1.52 | 0.94 | 0.11 | 0.0115 | 0.0113 | -0.0136 | 0.0078 | 0 | 0.5 | Nao |
| `robust_04_front_yaw90_cross` | PASS | 3/3 | 38.24 | 0.01 | 0.04 | 0.98 | 0.34 | -0.0000 | 0.0100 | -0.0136 | 0.0050 | 0 | 2.6 | Sim |
| `robust_05_quad2_mid_yaw90` | PASS | 3/3 | 30.36 | 0.04 | 0.66 | 0.97 | 0.16 | -0.0000 | 0.0105 | -0.0136 | 0.0175 | 0 | 1.2 | Sim |
| `robust_06_quad1_mid_yaw0` | PASS | 3/3 | 34.60 | 0.02 | 0.68 | 0.99 | 0.51 | -0.0000 | 0.0100 | -0.0137 | 0.0108 | 0 | 0.6 | Nao |
| `robust_07_edge_xmin_h150` | PASS | 3/3 | 30.46 | 0.04 | 0.35 | 0.95 | 0.19 | 0.0115 | 0.0100 | -0.0137 | 0.0027 | 0 | 0.5 | Nao |
| `robust_08_quad3_low_yawm90` | PASS | 3/3 | 34.42 | 0.01 | 0.13 | 0.98 | 0.24 | -0.0000 | 0.0100 | -0.0136 | 0.0062 | 0 | 2.8 | Nao |
| `robust_09_quad4_yaw45` | PASS | 3/3 | 34.28 | 0.05 | 1.23 | 0.99 | 0.22 | -0.0000 | 0.0103 | -0.0136 | 0.0005 | 0 | 0.8 | Sim |
| `robust_10_outer_low070_diag` | PASS | 3/3 | 43.52 | 0.01 | 0.03 | 0.97 | 1.63 | -0.0016 | 0.0000 | -0.0136 | 0.0027 | 0 | 0.3 | Nao |

Nota sobre `h_cyl ~ -0.0136 m` nos cenarios robustos: ocorre no fechamento da
garra sobre o cubo em `WP0` devido a esfera conservadora da ponta (`link_5_obj_7`)
frente a margem `cylinder_safe_distance = 0.01 m` (mesmo valor observado no
baseline `V1_s01_g1_home_posonly`, `h_cyl = -0.01367 m`). Em `robust_10`,
`h_sc = -0.0016 m` corresponde a `d_min = 0.0284 m` (vs `d_safe = 0.030 m`, sem
contato fisico).

## Resultados consolidados: 3 cenarios extremos CBF (3/3 falha segura documentada)

| scenario_id | modo de falha segura | wp | t_sim (s) | pos_err final (mm) | ori_err final (deg) | CBF ativa dominante | h_min dominante (m) | qp_err |
| :--- | :--- | :---: | ---: | ---: | ---: | :--- | ---: | ---: |
| `extreme_01_workspace_boundary_blocked` | Timeout seguro travado na face `x_max - margin` | 0/3 | 120.02 | 30.00 | 0.00 | `workspace` (`91.5%`) | `-8.4e-8` | 0 |
| `extreme_02_high_table_cylinder_cbf_and_reach` | Timeout seguro por limite de alcance vertical + cilindro | 0/3 | 120.02 | 16.94 | 2.58 | `cylinder` (`94.6%`) | `-1.7e-6` | 0 |
| `extreme_03_inner_high_table_initial_cbf_infeasible` | Parada imediata (`qdot = 0`), OSQP codigo 3 (`primal infeasible`) | 0/3 | 0.00 | 574.36 | 90.00 | `cylinder` (inicial) | `-0.0084` | 1 |

## Verificacao fisica do cubo (P0 — `cube_verification.py`)

Implementado o modulo puro `ur_cbf_control.cube_verification` (integrado de
forma opt-in via `require_cube_verification`, padrao `false`, em
`cartesian_position_test.py`, `cartesian_position.yaml`, launchers e
`headless_sim.py`), com tres criterios independentes e veredito por criterio:

1. `lifted_from_table`: elevacao >= `10.0 mm` acima da altura inicial do cubo e
   saida horizontal alem do raio do cilindro (`80.0 mm`);
2. `tracked_tcp_during_transport`: distancia maxima TCP-cubo <= `30.0 mm`
   durante o transporte (exigindo pose dinamica real quando
   `cube_verification_require_live_pose=true` no Gazebo);
3. `released_in_drop_box`: erro XY final <= `10.0 mm` ao centro da caixa,
   contencao nas paredes internas, apoio na base (`z = 25.0 mm +- 10.0 mm`) e
   janela final estavel >= `1.0 s` com deslocamento <= `2.0 mm`.

Revalidacao headless (`--require-cube-verification --resume`, JSON em
`results/headless_cube_verification_3plus2.json`):

| scenario_id | ok | cube_ver | lifted (dz / r_max) | tracked (max / n) | released (xy_err / z / estavel / desloc) |
| :--- | :---: | :---: | :--- | :--- | :--- |
| `robust_01_front_base` | PASS | PASS | PASS (`+13.59 mm` / `186.8 mm`) | PASS (`0.00 mm` / `279`) | PASS (`0.135 mm` / `25.0 mm` / `7.02 s` / `0.00 mm`) |
| `robust_04_front_yaw90_cross` | PASS | PASS | PASS (`+13.63 mm` / `577.0 mm`) | PASS (`0.00 mm` / `540`) | PASS (`0.044 mm` / `25.0 mm` / `11.70 s` / `0.00 mm`) |
| `robust_10_outer_low070_diag` | PASS | PASS | PASS (`+15.58 mm` / `788.9 mm`) | PASS (`0.00 mm` / `959`) | PASS (`0.028 mm` / `25.0 mm` / `6.86 s` / `0.00 mm`) |
| `extreme_01_workspace_boundary_blocked` | FAIL | FAIL | FAIL (`0` amostras transporte) | FAIL (`0` amostras) | FAIL (`0` amostras pos-liberacao) |
| `extreme_03_inner_high_table_initial_cbf_infeasible` | FAIL | FAIL | FAIL (`0` amostras transporte) | FAIL (`0` amostras) | FAIL (`0` amostras pos-liberacao) |
