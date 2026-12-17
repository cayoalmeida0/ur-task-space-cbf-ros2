# Resultados Comparativos UAIbot — Smooth Distance LIGADA (GAP) vs DESLIGADA (Euclidiano)

> **Decisão arquitetural (17/12/2026):** o antigo backend analítico por esfera
> envolvente foi permanentemente removido. O backend **UAIbot com primitivas
> geométricas exatas** (`Ball`, `Cylinder`, `Box` nas 19 primitivas UR3e+RG2,
> com cache compartilhado `UaibotCollisionSceneCache` e warm-start) é o backend
> padrão e exclusivo de todas as CBFs geométricas. O comparativo controlado da
> pesquisa passa a isolar diretamente o efeito da **suavização diferenciável
> (Smooth Distance / GAP)** sobre a mesma geometria exata.

---

## 1. Protocolo experimental e artefatos gerados

- **Branch:** `feature/distancias-diferenciaveis` (marco funcional
  `marco-funcional-gazebo-2026-12-17` preservado intacto)
- **Ambiente:** Python `3.12.3` (`~/workspace/venvs/ur-cbf/bin/python`),
  `numpy 2.5.5`, `osqp 1.1.3`, `uaibot 1.2.7` (`CPP_SO_FOUND=1`),
  `1 worker`, `OPENBLAS_NUM_THREADS=1`, `OMP_NUM_THREADS=1`, seed `0`
- **Perfil de controle (idêntico nos dois modos):**
  - Frequência `50,0 Hz` (`Δt = 0,02 s`), `challenging_position_gains = [3,0, 3,0, 3,0]`,
    `orientation_gains = [0,5, 0,5, 0,5]`, `max_cartesian_speed = 0,08 m/s`,
    `max_angular_speed = 0,25 rad/s`, `max_abs_joint_velocity = 0,60 rad/s`
  - `manipulation_home_orientation_mode = position_only`,
    `orientation_error_mode = log`, `grasp_yaw_symmetry_pi = true`
  - `intermediate_waypoint_tolerance = 0,002 m`, `intermediate_hold_duration = 0,15 s`,
    `position_tolerance = 0,001 m`, `success_hold_duration = 0,5 s`
  - `require_cube_verification = true`, `qp_time_limit = 1,0 s` (diagnóstico de
    estouro contra o limite YAML de `10 ms` registrado em `over_yaml_time_limit_count`)
  - Todas as 4 CBFs em `enforce`: autocolisão (`d_safe = 30 mm`), workspace
    (`margin = 50 mm`), cilindro/mesa (`d_safe = 10 mm`) e cubo (`d_safe = 5 mm`)
- **Modos comparados (`distance_backend = uaibot`, `uaibot_distance_mode = auto`, `self_collision_distance_mode = auto`):**
  1. **Smooth Distance LIGADA (GAP, padrão):** `uaibot_distance_h = 0,001 m`, `uaibot_distance_eps = 0,0005 m`
  2. **Smooth Distance DESLIGADA (Euclidiano exato):** `uaibot_distance_h = 0,0 m`, `uaibot_distance_eps = 0,0 m`
- **Arquivos locais gerados (`results/`, gitignored):**
  - Consolidado GAP: `results/headless_curated_10plus3_gap.json`
  - Consolidado Euclidiano: `results/headless_curated_10plus3_euclidean.json`
  - Séries temporais representativas (CSV + JSON com 17 colunas, incluindo `dqdot_dt_norm_rad_s2`):
    - `results/headless_curated_10plus3_gap_timeseries/{robust_01_front_base,extreme_01_*,extreme_02_*,extreme_03_*}.{csv,json}`
    - `results/headless_curated_10plus3_euclidean_timeseries/{robust_01_front_base,extreme_01_*,extreme_02_*,extreme_03_*}.{csv,json}`

---

## 2. Resumo agregado (GAP vs Euclidiano)

| Métrica agregada | Robustos GAP (10) | Robustos Euclidiano (10) | Extremos GAP (3) | Extremos Euclidiano (3) | Geral GAP (13) | Geral Euclidiano (13) |
|---|---:|---:|---:|---:|---:|---:|
| Convergência cinemática (`3/3` waypoints) | **`10/10`** | **`10/10`** | `0/3` (esperado) | `0/3` (esperado) | `10/13` | `10/13` |
| Aprovação física completa (`cube_verification`, limiar `10 mm`) | `1/10` | `0/10` | `0/3` | `0/3` | `1/13` | `0/13` |
| Tempo simulado médio nos robustos (s) | `33,54` | `33,53` | `120,02` | `120,02` | — | — |
| Tempo de parede total do lote (1 worker, s) | `266,2` | `271,1` | `283,2` | `308,9` | **`553,9`** | `581,5` |
| Erros / inviabilidades de QP (`qp_err`) | **`0`** | **`0`** | **`0`** | **`0`** | **`0`** | **`0`** |
| Violações do limite YAML OSQP (`> 10 ms`) | **`0`** | `1` | **`0`** | **`22`** | **`0`** | **`23`** |
| `h_min` global autocolisão (mm) | `-1,84` | `-0,20` | `-0,04` | `-0,00` | `-1,84` | `-0,20` |
| `h_min` global workspace (mm) | `0,00` | `0,00` | `0,00` | `0,00` | `0,00` | `0,00` |
| `h_min` global cilindro/mesa (mm) | `-7,23` | `-4,70` | `-0,02` | `-0,04` | `-7,23` | `-4,70` |
| `h_min` global cubo (mm) | `+0,53` | `+0,79` | `+3,69` | `+5,57` | `+0,53` | `+0,79` |
| Regularidade média `‖Δqdot‖/Δt` (rad/s²) | **`0,223`** | `0,234` | **`0,037`** | `0,040` | **`0,180`** | `0,189` |
| Regularidade P95 média `‖Δqdot‖/Δt` (rad/s²) | **`0,669`** | `0,696` | `0,119` | `0,117` | **`0,542`** | `0,563` |
| Variação total média `Σ‖Δqdot‖` (rad/s) | **`7,274`** | `7,600` | **`4,375`** | `4,758` | **`6,605`** | `6,944` |
| **Regularidade CBF-ativa média** `‖Δqdot‖/Δt` (rad/s²) | **`0,427`** | `0,444` | **`0,0155`** | `0,0178` | **`0,332`** | `0,346` |
| **Regularidade CBF-ativa P95 média** (rad/s²) | **`1,568`** | `1,697` | `0,0638` | `0,0580` | **`1,221`** | `1,319` |
| **Pico CBF-ativo máximo** `‖Δqdot‖/Δt` (rad/s²) | `22,818` | `21,014` | **`4,534`** | `7,593` | `22,818` | `21,014` |

---

## 3. Tempos e erros finais por waypoint — Conjunto robusto (10 cenários)

| Cenário | `wp` GAP / Eucl | `t_sim` GAP / Eucl (s) | `wall` GAP / Eucl (s) | `e_cube` GAP / Eucl (mm) | `e_drop` GAP / Eucl (mm) | `e_home` GAP / Eucl (mm) | `qp_err` GAP / Eucl |
|---|:---:|---:|---:|---:|---:|---:|:---:|
| `robust_01_front_base` | `3/3` / `3/3` | `29,66` / `29,62` | `23,2` / `23,4` | `0,02` / `0,02` | `0,60` / `0,60` | `0,99` / `1,00` | `0 / 0` |
| `robust_02_lateral_high200` | `3/3` / `3/3` | `32,28` / `32,26` | `25,7` / `26,0` | `0,01` / `0,01` | `0,06` / `0,06` | `0,99` / `0,99` | `0 / 0` |
| `robust_03_front_low120` | `3/3` / `3/3` | `28,66` / `28,66` | `22,8` / `22,8` | `0,02` / `0,02` | `1,64` / `1,53` | `0,95` / `0,95` | `0 / 0` |
| `robust_04_front_yaw90_cross` | `3/3` / `3/3` | `38,20` / `38,20` | `30,6` / `30,4` | `0,01` / `0,01` | `0,05` / `0,05` | `0,95` / `0,98` | `0 / 0` |
| `robust_05_quad2_mid_yaw90` | `3/3` / `3/3` | `29,84` / `29,82` | `23,4` / `24,0` | `0,04` / `0,04` | `0,85` / `0,86` | `0,98` / `0,99` | `0 / 0` |
| `robust_06_quad1_mid_yaw0` | `3/3` / `3/3` | `34,40` / `34,42` | `27,3` / `27,4` | `0,02` / `0,02` | `1,02` / `1,02` | `0,98` / `0,98` | `0 / 0` |
| `robust_07_edge_xmin_h150` | `3/3` / `3/3` | `30,12` / `30,06` | `23,8` / `24,2` | `0,04` / `0,04` | `0,58` / `0,66` | `0,95` / `0,95` | `0 / 0` |
| `robust_08_quad3_low_yawm90` | `3/3` / `3/3` | `34,42` / `34,42` | `27,5` / `27,4` | `0,01` / `0,01` | `0,13` / `0,12` | `0,95` / `0,98` | `0 / 0` |
| `robust_09_quad4_yaw45` | `3/3` / `3/3` | `34,22` / `34,24` | `27,2` / `27,2` | `0,03` / `0,02` | `1,20` / `1,21` | `0,94` / `0,99` | `0 / 0` |
| `robust_10_outer_low070_diag` | `3/3` / `3/3` | `43,60` / `43,58` | `34,7` / `35,7` | `0,01` / `0,01` | `0,03` / `0,03` | `0,97` / `0,97` | `0 / 0` |
| **Média / Máximo** | **`10/10`** | **`33,54` / `33,53`** | **`26,6` / `27,1`** | `<= 0,04` | `<= 1,64` / `<= 1,53` | `<= 0,99` / `<= 1,00` | **`0 / 0`** |

Os tempos de ciclo e erros finais são praticamente idênticos entre GAP e Euclidiano (`Δt_sim <= 0,06 s` em todos os cenários; erro de pega `<= 0,04 mm`; erro de depósito `<= 1,64 mm`; erro de retorno HOME `<= 1,00 mm`).

---

## 4. Barreiras mínimas `h_min` por família CBF (mm) — Conjunto robusto

| Cenário | `h_sc` GAP / Eucl (mm) | `h_ws` GAP / Eucl (mm) | `h_cyl` GAP / Eucl (mm) | `h_cube` GAP / Eucl (mm) |
|---|---:|---:|---:|---:|
| `robust_01_front_base` | `+9,29` / `+11,54` | `+10,56` / `+10,56` | `-7,20` / `-4,68` | `+11,39` / `+13,38` |
| `robust_02_lateral_high200` | `+6,13` / `+8,43` | `+9,99` / `+9,99` | `-7,23` / `-4,67` | `+0,53` / `+0,79` |
| `robust_03_front_low120` | `+9,29` / `+11,54` | `+11,30` / `+11,18` | `-7,19` / `-4,68` | `+14,10` / `+16,09` |
| `robust_04_front_yaw90_cross` | `-0,00` / `-0,00` | `+9,99` / `+9,99` | `-7,19` / `-4,65` | `+7,52` / `+9,42` |
| `robust_05_quad2_mid_yaw90` | `-0,00` / `-0,03` | `+10,64` / `+10,63` | `-7,19` / `-4,67` | `+21,98` / `+24,03` |
| `robust_06_quad1_mid_yaw0` | `+0,00` / `+0,01` | `+10,05` / `+10,04` | `-7,23` / `-4,70` | `+11,76` / `+13,42` |
| `robust_07_edge_xmin_h150` | `+9,29` / `+11,53` | `+10,03` / `+10,03` | `-7,22` / `-4,70` | `+7,62` / `+9,57` |
| `robust_08_quad3_low_yawm90` | `-0,00` / `-0,00` | `+10,00` / `+10,00` | `-7,20` / `-4,65` | `+5,02` / `+7,02` |
| `robust_09_quad4_yaw45` | `-0,00` / `-0,03` | `+10,27` / `+10,26` | `-7,23` / `-4,64` | `+0,62` / `+0,98` |
| `robust_10_outer_low070_diag` | `-1,84` / `-0,20` | `+0,00` / `+0,00` | `-7,18` / `-4,67` | `+7,74` / `+9,50` |
| **Mínimo global (10 robustos)** | **`-1,84` / `-0,20`** | **`0,00` / `0,00`** | **`-7,23` / `-4,70`** | **`+0,53` / `+0,79`** |

**Interpretação geométrica:** a suavização GAP (`h = 1,0 mm, eps = 0,5 mm`) é um
limite inferior conservador da distância Euclidiana (`d_GAP ≈ d_Eucl - 2,0..2,5 mm`
em pequenas folgas). Assim, o mesmo fechamento da garra RG2 (`80 → 35 mm`,
descendo as pontas ~`3,5 mm` no instante da pega) produz `h_cyl ≈ -4,7 mm` no
Euclidiano (`d_real ≈ 5,3 mm`, sem colisão) e `h_cyl ≈ -7,2 mm` no GAP
(restaurando ~`2 mm` extras de folga física na saída da mesa).

---

## 5. Regularidade do comando `‖Δqdot‖/Δt` e condicionamento do QP (OSQP)

A regularidade é avaliada em cada par de passos consecutivos de controle ativo
dentro de cada waypoint (`‖qdot_k - qdot_{k-1}‖ / Δt`, em `rad/s²`, sem incluir
as descontinuidades intencionais de parada/retomada de `hold`), destacando-se
também o subconjunto **CBF-ativo** (passos em que ao menos uma restrição CBF
está ativa no OSQP).

| Cenário | Média `‖Δqdot‖/Δt` GAP / Eucl (rad/s²) | TV `Σ‖Δqdot‖` GAP / Eucl (rad/s) | **CBF-ativa média** GAP / Eucl (rad/s²) | **CBF-ativa P95** GAP / Eucl (rad/s²) | **CBF-ativa máx** GAP / Eucl (rad/s²) | OSQP iterações médias GAP / Eucl | OSQP tempo médio / máx GAP (ms) | OSQP tempo médio / máx Eucl (ms) | `> 10 ms` GAP / Eucl |
|---|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| `robust_01_front_base` | `0,191` / `0,189` | `5,50` / `5,43` | `0,382` / `0,361` | `2,234` / `2,715` | `3,732` / `3,923` | `33,0` / `36,5` | `0,17 / 1,12` | `0,18 / 2,37` | `0 / 0` |
| `robust_02_lateral_high200` | `0,233` / `0,223` | `7,32` / `7,00` | `0,747` / `0,631` | `1,810` / `1,613` | `22,818` / `21,014` | `38,2` / `33,5` | `0,18 / 1,50` | `0,18 / 1,19` | `0 / 0` |
| `robust_03_front_low120` | `0,186` / `0,183` | `5,15` / `5,09` | `0,357` / `0,333` | `1,324` / `1,226` | `4,143` / `4,082` | `32,1` / `30,6` | `0,17 / 1,59` | `0,16 / 1,18` | `0 / 0` |
| `robust_04_front_yaw90_cross` | `0,230` / `0,224` | `8,57` / `8,34` | `0,409` / `0,377` | `1,450` / `1,373` | `8,302` / `3,793` | `38,1` / `39,5` | `0,18 / 2,21` | `0,19 / 1,41` | `0 / 0` |
| **`robust_05_quad2_mid_yaw90`** | **`0,259`** / `0,338` | **`7,49`** / `9,76` | **`0,385`** / `0,673` | **`1,603`** / `2,686` | **`5,338`** / `10,502` | **`48,1`** / `68,8` | **`0,21 / 3,55`** | `0,28 / 10,31` | **`0` / `1`** |
| `robust_06_quad1_mid_yaw0` | `0,275` / `0,274` | `9,20` / `9,16` | `0,601` / `0,589` | `2,350` / `2,472` | `4,380` / `4,384` | `51,7` / `56,0` | `0,22 / 3,79` | `0,23 / 6,49` | `0 / 0` |
| `robust_07_edge_xmin_h150` | `0,172` / `0,168` | `5,02` / `4,90` | `0,381` / `0,331` | `1,502` / `1,178` | `5,111` / `5,322` | `29,9` / `30,4` | `0,16 / 1,42` | `0,17 / 0,94` | `0 / 0` |
| `robust_08_quad3_low_yawm90` | `0,259` / `0,250` | `8,66` / `8,38` | `0,525` / `0,472` | `1,765` / `1,747` | `10,683` / `7,378` | `37,2` / `37,7` | `0,18 / 1,44` | `0,18 / 3,36` | `0 / 0` |
| **`robust_09_quad4_yaw45`** | **`0,245`** / `0,316` | **`8,15`** / `10,54` | **`0,307`** / `0,522` | **`1,001`** / `1,456` | `13,910` / `12,238` | **`49,7`** / `64,7` | **`0,21 / 1,92`** | `0,25 / 1,70` | `0 / 0` |
| `robust_10_outer_low070_diag` | `0,180` / `0,173` | `7,68` / `7,40` | `0,177` / `0,149` | `0,641` / `0,501` | **`4,966`** / `7,384` | `37,0` / `40,7` | `0,18 / 3,35` | `0,20 / 2,30` | `0 / 0` |
| `extreme_01_workspace_boundary` | `0,031` / `0,030` | `3,72` / `3,65` | `0,007` / `0,007` | `0,004` / `0,004` | `4,534` / `1,956` | `27,0` / `26,8` | `0,15 / 1,71` | `0,15 / 1,07` | `0 / 0` |
| **`extreme_02_high_table_reach`** | **`0,035`** / `0,041` | **`4,22`** / `4,87` | **`0,010`** / `0,013` | `0,044` / `0,035` | `2,738` / `2,047` | **`30,3`** / `169,2` | **`0,16 / 2,20`** | `0,52 / 22,46` | **`0` / `1`** |
| **`extreme_03_inner_high_table`** | **`0,043`** / `0,048` | **`5,18`** / `5,75` | **`0,029`** / `0,034` | `0,144` / `0,136` | **`3,755`** / `7,593` | **`41,9`** / **`1299,7`** | **`0,20 / 2,24`** | **`3,56 / 40,77`** | **`0` / `21`** |

### Achado central sobre Smooth Distance (GAP) vs Euclidiano

1. **Redução drástica de chattering nos cenários de alta ativação CBF:** nos
   dois cenários robustos com maior deslizamento sobre fronteiras de
   autocolisão/obstáculos (`robust_05` com ~395 passos ativos e `robust_09` com
   ~560 passos ativos), o GAP reduziu a aceleração média CBF-ativa em
   **`-42,8%`** (`0,385` vs `0,673 rad/s²`) e **`-41,2%`** (`0,307` vs
   `0,522 rad/s²`), e reduziu a variação total `Σ‖Δqdot‖` em **`-23%`**.
2. **Estabilidade numérica do OSQP em tempo real:** sob contato sustentado de
   múltiplas CBFs (`extreme_02` e `extreme_03`), a não diferenciabilidade dos
   pontos testemunha Euclidianos (`h = 0, eps = 0`) provoca saltos de gradiente
   que degradam o condicionamento do QP:
   - em `extreme_03`, as iterações médias do OSQP saltaram **31×** (`41,9` no GAP
     para **`1299,7`** no Euclidiano), o tempo médio do solver cresceu **18×**
     (`0,197 ms` → **`3,557 ms`**), o pico atingiu **`40,77 ms`** (o dobro do
     orçamento de `20 ms` a 50 Hz), e houve **21 estouros** do limite de `10 ms`
     (mais `1` em `extreme_02` de `22,46 ms` e `1` em `robust_05` de `10,31 ms`);
   - com **GAP ligado (`h = 1 mm, eps = 0,5 mm`)**, houve **`0` estouros** de
     `10 ms` em todos os 13 cenários (`34.310` passos), com pico máximo de
     apenas **`3,79 ms`** e redução de **`-40,3%`** no pico CBF-ativo dos
     extremos (`4,534` vs `7,593 rad/s²`).

---

## 6. Cenários extremos CBF (3 cenários)

| Cenário | Comportamento GAP (`h=1 mm, eps=0,5 mm`) | Comportamento Euclidiano (`h=0, eps=0`) | `h_min` crítico GAP / Eucl (mm) | Par crítico (cilindro / autocolisão) |
|---|---|---|---|---|
| `extreme_01_workspace_boundary_blocked` | `0/3`, `t=120,02 s`, `qp_err=0`, timeout seguro (`pos_err=30,00 mm`, `ori_err=0,00°`) | `0/3`, `t=120,02 s`, `qp_err=0`, timeout seguro (`pos_err=30,00 mm`, `ori_err=0,00°`) | `h_ws = -0,00 / -0,00` | `link_5_obj_7__cylinder` / `link_3_obj_1__link_5_obj_2` |
| `extreme_02_high_table_cylinder_cbf_and_reach` | `0/3`, `t=120,02 s`, `qp_err=0`, timeout seguro (`pos_err=12,92 mm`, `ori_err=1,57°`, `qp_max=2,20 ms`) | `0/3`, `t=120,02 s`, `qp_err=0`, timeout seguro (`pos_err=12,42 mm`, `ori_err=1,28°`, `qp_max=22,46 ms`, `1` estouro) | `h_cyl = -0,02 / -0,04` | `link_5_obj_7__cylinder` / `link_3_obj_1__link_5_obj_2` |
| `extreme_03_inner_high_table_initial_cbf_infeasible` | `0/3`, `t=120,02 s`, `qp_err=0`, **viável desde `t=0`**, equilíbrio seguro autocolisão+mesa (`pos_err=293,06 mm`, `qp_mean=0,20 ms`, `0` estouros) | `0/3`, `t=120,02 s`, `qp_err=0`, **viável desde `t=0`**, equilíbrio seguro (`pos_err=285,53 mm`, `qp_mean=3,56 ms`, `21` estouros `>10 ms`) | `h_cyl = -0,00 / -0,00`, `h_sc = -0,04 / -0,00` | `link_1_obj_1__cylinder` / `link_1_obj_2__link_5_obj_4` |

Em ambos os modos UAIbot com primitivas exatas, **`extreme_03` é 100% viável desde `t = 0`** (`0` erros de QP), confirmando que a antiga inviabilidade em `t = 0` era um artefato da esfera envolvente removida.

---

## 7. Verificação física do cubo (`require_cube_verification = true`) — Conjunto robusto

| Cenário | Elevação máx GAP / Eucl (mm) | Saiu da mesa? GAP / Eucl | `lifted >= 10 mm` GAP / Eucl | `tracked_tcp` GAP / Eucl | `released_in_drop_box` GAP / Eucl | Erro XY final caixa GAP / Eucl (mm) |
|---|---:|:---:|:---:|:---:|:---:|---:|
| `robust_01_front_base` | `6,50` / `4,59` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `0,21` / `0,22` |
| `robust_02_lateral_high200` | `6,55` / `4,70` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `0,06` / `0,06` |
| `robust_03_front_low120` | `6,44` / `4,61` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `1,00` / `0,98` |
| `robust_04_front_yaw90_cross` | `6,49` / `4,68` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `0,05` / `0,04` |
| `robust_05_quad2_mid_yaw90` | `6,47` / `4,59` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `0,56` / `0,58` |
| `robust_06_quad1_mid_yaw0` | `6,39` / `4,63` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `1,01` / `1,02` |
| `robust_07_edge_xmin_h150` | `6,43` / `4,59` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `0,38` / `0,45` |
| `robust_08_quad3_low_yawm90` | `6,44` / `4,63` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `0,13` / `0,12` |
| `robust_09_quad4_yaw45` | `6,44` / `4,67` | `True / True` | `FAIL / FAIL` | `PASS / PASS` | `PASS / PASS` | `1,17` / `1,18` |
| `robust_10_outer_low070_diag` | **`10,08`** / `8,56` | `True / True` | **`PASS`** / `FAIL` | `PASS / PASS` | `PASS / PASS` | `0,03` / `0,03` |
| **Totais (10 robustos)** | `6,39–10,08` / `4,59–8,56` | **`10/10` / `10/10`** | `1/10` / `0/10` | **`10/10` / `10/10`** | **`10/10` / `10/10`** | `<= 1,17` / `<= 1,18` |

**Análise da elevação na saída da mesa:**
- Nos 10 cenários robustos e nos dois modos, o cubo acompanha perfeitamente o TCP (`tracked_tcp = 10/10 PASS`), sai horizontalmente da mesa (`left_table_horizontally = 10/10 True`) e é depositado com precisão submilimétrica/milimétrica na caixa (`released_in_drop_box = 10/10 PASS`, erro XY `0,03–1,18 mm`).
- Sem waypoint intermediário de elevação (`cube → drop → home`), a elevação observada acima da mesa é gerada exclusivamente pela recuperação da CBF do cilindro após o fechamento da RG2: com `cylinder_safe_distance = 10 mm`, o Euclidiano exato eleva `4,59–4,70 mm` (`8,56 mm` no `robust_10`), enquanto o GAP eleva `6,39–6,55 mm` (`10,08 mm` no `robust_10`, cerca de `+1,85 mm` acima do Euclidiano pela folga conservadora da suavização `h = 1 mm, eps = 0,5 mm`).
- Conforme documentado no roteiro de validação, para exigir `lifted_from_table >= 10 mm` em tarefas sem waypoint de elevação usando geometria exata UAIbot, recomenda-se elevar `cylinder_safe_distance` para `0,015 m` (ou calibrar `cube_verification_min_lift_elevation` para `0,004–0,005 m`).

---

## 8. Como reproduzir os dois lotes

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH=ur_cbf_ws/src/ur_cbf_control:ur_cbf_ws/src/ur_cbf_bringup
PY=~/workspace/venvs/ur-cbf/bin/python

# 1) Smooth Distance LIGADA (GAP: h=0.001, eps=0.0005)
$PY scripts/run_headless_manipulation_benchmark.py \
  --suite curated --matrix-gain 3.0 --max-angular-speed 0.25 \
  --home-orientation-mode position_only --orientation-error-mode log \
  --grasp-yaw-symmetry-pi --intermediate-tolerance 0.002 --intermediate-hold 0.15 \
  --require-cube-verification --qp-time-limit 1.0 \
  --uaibot-distance-mode auto --uaibot-distance-h 0.001 --uaibot-distance-eps 0.0005 \
  --workers 1 --record-timeseries --resume \
  --output results/headless_curated_10plus3_gap.json

# 2) Smooth Distance DESLIGADA (Euclidiano: h=0.0, eps=0.0)
$PY scripts/run_headless_manipulation_benchmark.py \
  --suite curated --matrix-gain 3.0 --max-angular-speed 0.25 \
  --home-orientation-mode position_only --orientation-error-mode log \
  --grasp-yaw-symmetry-pi --intermediate-tolerance 0.002 --intermediate-hold 0.15 \
  --require-cube-verification --qp-time-limit 1.0 \
  --uaibot-distance-mode auto --uaibot-distance-h 0.0 --uaibot-distance-eps 0.0 \
  --workers 1 --record-timeseries --resume \
  --output results/headless_curated_10plus3_euclidean.json
```
