# Etapa 2 — Backend Opt-in de Distâncias Diferenciáveis UAIbot e Benchmark 10+3

> [!NOTE]
> **Documento histórico (etapa de transição):** registra a fase em que o backend UAIbot era opt-in e comparado contra o antigo backend analítico (esfera envolvente). A partir de 17/12/2026 o backend analítico foi permanentemente removido e o UAIbot com primitivas exatas passou a ser o backend padrão e exclusivo. Consulte [`docs/RESULTADOS_GAP_VS_EUCLIDIANO.md`](RESULTADOS_GAP_VS_EUCLIDIANO.md) para o comparativo atual entre Smooth Distance LIGADA (GAP `h=0,001 m, eps=0,0005 m`) e DESLIGADA (Euclidiano `h=0, eps=0`).

- **Branch:** `feature/distancias-diferenciaveis`
- **Marco funcional preservado:** `marco-funcional-gazebo-2026-12-17`
- **Baseline analítico:** [`results/headless_curated_10plus3_final.json`](../results/headless_curated_10plus3_final.json) e [`results/headless_cube_verification_3plus2.json`](../results/headless_cube_verification_3plus2.json)
- **Execução UAIbot GAP (`h=1 mm, eps=0,5 mm`, C++ compartilhado, `--require-cube-verification`, `--resume`):** [`results/headless_curated_10plus3_uaibot_gap.json`](../results/headless_curated_10plus3_uaibot_gap.json)

---

## 1. Implementação opt-in (defaults preservados)

- **Módulo novo:** `ur_cbf_ws/src/ur_cbf_control/ur_cbf_control/uaibot_distance_backend.py`
  - `UaibotCollisionSceneCache`: compartilha `1× robot.jac_geo(q, "dh", mode="python")` e `1× set_ani_frame` em primitivas reutilizáveis por ciclo (limpando `pc._frames`), com warm-start indexado por `(cache_key, pair_id)`, retry fora do eixo contra `NaN` de `Cylinder.projection`, e sincronização em `UaibotKinematics.set_gripper_width(...)`.
  - Avaliadores `evaluate_uaibot_cylinder_obstacle_distances`, `evaluate_uaibot_box_obstacle_distances` (com suporte a orientação 3×3 ou quaternion) e `evaluate_uaibot_self_collision_distances` retornando exatamente `CylinderObstacleDistances`, `BoxObstacleDistances` e `SelfCollisionDistances`.
- **Parâmetros opt-in (YAML, launchers, nó ROS 2 e headless):**
  - `distance_backend: analytic` (padrão preservado; `uaibot` opt-in)
  - `cylinder_distance_backend`, `cube_distance_backend`, `drop_box_distance_backend` (padrão `""`, herdam o global)
  - `self_collision_distance_mode: python` (padrão preservado; `auto|c++` opt-in)
  - `uaibot_distance_mode: auto`, `uaibot_distance_h: 0.001`, `uaibot_distance_eps: 0.0005`, `uaibot_distance_tolerance: 0.0005`, `uaibot_distance_max_iterations: 20`
  - Todos registrados no JSON experimental e incluídos no `config_fingerprint` do `--resume`.

---

## 2. Benchmark Headless 10+3: `analytic` vs `uaibot` GAP (`1 mm; 0,5 mm`)

Mesmo perfil de velocidade nos dois conjuntos: ganho `3,0`, `max_angular_speed=0,25 rad/s`, `home_orientation_mode=position_only`, `orientation_error_mode=log`, `grasp_yaw_symmetry_pi=true`, `intermediate_tolerance=2 mm`, `intermediate_hold=0,15 s`, `qp_time_limit=1,0 s`, 50 Hz.

### 2.1 Conjunto robusto (10 cenários)

| Cenário | `t_sim` Ana / UAI (s) | `wp` Ana / UAI | `h_cyl` Ana / UAI (mm) | `qp_err` Ana / UAI | `e_drop` UAI (mm) | `e_home` UAI (mm) | Elevação UAI (mm) | `cube_ver` UAI (`lift/trk/drop`) |
|---|---:|:---:|---:|:---:|---:|---:|---:|:---:|
| `robust_01_front_base` | `30,20 / 29,66` | `3/3 / 3/3` | `-13,65 / -7,20` | `0 / 0` | `0,60` | `0,99` | `6,50` | `F / P / P` |
| `robust_02_lateral_high200` | `32,26 / 32,28` | `3/3 / 3/3` | `-13,57 / -7,23` | `0 / 0` | `0,06` | `0,99` | `6,55` | `F / P / P` |
| `robust_03_front_low120` | `28,92 / 28,66` | `3/3 / 3/3` | `-13,64 / -7,19` | `0 / 0` | `1,64` | `0,95` | `6,44` | `F / P / P` |
| `robust_04_front_yaw90_cross` | `38,24 / 38,20` | `3/3 / 3/3` | `-13,61 / -7,19` | `0 / 0` | `0,05` | `0,95` | `6,49` | `F / P / P` |
| `robust_05_quad2_mid_yaw90` | `30,36 / 29,84` | `3/3 / 3/3` | `-13,63 / -7,19` | `0 / 0` | `0,85` | `0,98` | `6,47` | `F / P / P` |
| `robust_06_quad1_mid_yaw0` | `34,60 / 34,40` | `3/3 / 3/3` | `-13,66 / -7,23` | `0 / 0` | `1,02` | `0,98` | `6,39` | `F / P / P` |
| `robust_07_edge_xmin_h150` | `30,46 / 30,12` | `3/3 / 3/3` | `-13,66 / -7,22` | `0 / 0` | `0,58` | `0,95` | `6,43` | `F / P / P` |
| `robust_08_quad3_low_yawm90` | `34,42 / 34,42` | `3/3 / 3/3` | `-13,61 / -7,20` | `0 / 0` | `0,13` | `0,95` | `6,44` | `F / P / P` |
| `robust_09_quad4_yaw45` | `34,28 / 34,22` | `3/3 / 3/3` | `-13,58 / -7,23` | `0 / 0` | `1,20` | `0,94` | `6,44` | `F / P / P` |
| `robust_10_outer_low070_diag` | `43,52 / 43,60` | `3/3 / 3/3` | `-13,64 / -7,18` | `0 / 0` | `0,03` | `0,97` | `10,08` | **`P / P / P`** |
| **Média / Total** | **`33,73 / 33,54 s`** | **`10/10` cinemático** | **`-13,66 / -7,23`** | **`0 / 0`** | `<= 1,64` | `<= 0,99` | `6,39–10,08` | `1/10 lift>=10mm; 10/10 trk & drop` |

### 2.2 Cenários extremos CBF (3 cenários)

| Cenário | Analítico (`t_sim`, `h_cyl`, `qp_err`, motivo) | UAIbot GAP (`t_sim`, `h_cyl`, `qp_err`, motivo) |
|---|---|---|
| `extreme_01_workspace_boundary_blocked` | `120,02 s`, `h_cyl=+0,62 mm`, `qp_err=0` — timeout seguro (`pos_err=30,00 mm`) | `120,02 s`, `h_cyl=+7,20 mm`, `qp_err=0` — timeout seguro (`pos_err=30,00 mm`) |
| `extreme_02_high_table_cylinder_cbf_and_reach` | `120,02 s`, `h_cyl=-0,01 mm`, `qp_err=0` — timeout seguro (`pos_err=16,94 mm`) | `120,02 s`, `h_cyl=-0,02 mm`, `qp_err=0` — timeout seguro (`pos_err=12,92 mm`) |
| **`extreme_03_inner_high_table_initial_cbf_infeasible`** | **`0,00 s`, `h_cyl=-8,40 mm` (`link_0_obj_0`), `qp_err=1` (`primal infeasible`)** | **`120,02 s`, `h_cyl=-0,00 mm` (`link_1_obj_1`), `qp_err=0` (viável desde `t=0`, equilíbrio seguro de autocolisão + mesa)** |

---

## 3. Achado geométrico relevante sobre `lifted_from_table` (`6,5 mm` vs `13,6 mm`)

Com `distance_backend=uaibot`, todos os 10 cenários robustos atingiram `3/3` waypoints (`kinematic_approved=True`), com `0` erros de QP, `tracked_tcp_during_transport = 10/10 PASS` e `released_in_drop_box = 10/10 PASS` (`drop_xy <= 1,64 mm`, estabilidade `PASS`), além de `left_table_horizontally = 10/10 True`.

Nos cenários `robust_01..09`, o critério `lifted_from_table` registrou elevação máxima de **`6,39–6,55 mm`** (abaixo do limiar padrão `10,00 mm`), enquanto no analítico registrava **`13,59–13,63 mm`**:
- **Causa exata:** a tarefa de manipulação não possui waypoint explícito de elevação (`cube → drop → home`). Ao fechar a RG2 de `80 mm` para `35 mm`, as pontas (`link_5_obj_6/7`) descem ~`3,5 mm`. No backend analítico, a esfera envolvente das pontas (`R_bound = 29,0 mm` vs meia-altura `20,0 mm`) adicionava **`+9,0 mm` de inflação artificial**, levando `h_cyl` a `-13,65 mm` e forçando um salto vertical de `13,6 mm`. No backend UAIbot exato (sem inflação de esfera), `h_cyl` vai a `-7,20 mm` e a recuperação CBF sobe exatamente **`~6,5 mm`** para restaurar a folga real de `10 mm` antes de sair da mesa.
- **Ação recomendada para ensaios opt-in com `distance_backend=uaibot` + `require_cube_verification=true`:** ajustar `cylinder_safe_distance` para `0,015 m` (garantindo folga física de `15 mm` e elevação `> 11 mm`) ou ajustar `cube_verification_min_lift_elevation` para `0,005 m` quando se avalia a geometria exata sem waypoint intermediário de elevação.
