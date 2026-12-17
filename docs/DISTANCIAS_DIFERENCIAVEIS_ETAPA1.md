# Etapa 1 — Investigação de Viabilidade: Distâncias Diferenciáveis UAIbot em Todas as CBFs

> [!NOTE]
> **Documento histórico (etapa de transição):** registra o estudo de viabilidade que fundamentou a migração do antigo backend analítico (esfera envolvente) para o UAIbot. A partir de 17/12/2026 o backend analítico foi permanentemente removido e o UAIbot com primitivas exatas tornou-se o backend padrão e exclusivo. Consulte [`docs/RESULTADOS_GAP_VS_EUCLIDIANO.md`](RESULTADOS_GAP_VS_EUCLIDIANO.md) para o comparativo atual (GAP vs Euclidiano).

- **Branch:** `feature/distancias-diferenciaveis`
- **Marco funcional preservado:** tag/branch `marco-funcional-gazebo-2026-12-17`
- **Biblioteca avaliada:** `uaibot==1.2.7` (`CPP_SO_FOUND=1`), Python 3.12.3, OSQP 1.1.3
- **Script reprodutível:** [`scripts/prototype_uaibot_distances.py`](../scripts/prototype_uaibot_distances.py)

---

## 1. Representação de obstáculos e descobertas na API do UAIbot 1.2.7

O UAIbot 1.2.7 expõe primitivas métricas (`Cylinder`, `Box`, `Ball`) compatíveis com `Utils.compute_dist(obj_a, obj_b, p_a_init, tol, no_iter_max, h, eps, mode)` tanto em modo `python` (distância Euclidiana, `h=0, eps=0`) quanto em modo `c++` (GJK Euclidiano para `h=0, eps=0` ou distância diferenciável GAP — *Generalized Alternating Projection* — para `h>0, eps>0`).

### Mapeamento dos 3 obstáculos da cena no frame DH `base`

| Obstáculo | Objeto UAIbot | Transformação homogênea (`htm`) no frame DH `base` | Observação |
|---|---|---|---|
| Mesa cilíndrica | `ub.Cylinder(htm, radius=r, height=H)` | `Utils.trn([cx, cy, H / 2])` | Eixo local Z vertical (`z ∈ [0, H]`) |
| Cubo da tarefa | `ub.Box(htm, width=s, depth=s, height=s)` | `T_cube` (posição + orientação quaternária) | Suporta rotação dinâmica do cubo (não limitado a AABB) |
| Caixa de depósito (`drop_box`) | `ub.Box(htm, width=sx, depth=sy, height=sz)` | `Utils.trn([dx, dy, drop_box_center_z])` | Alinhada ao frame `base` |

### Armadilhas críticas descobertas no UAIbot 1.2.7

1. **Não chamar `robot.compute_dist(...)` diretamente:**
   - Em `mode="python"`, `_compute_dist_python` dispara `ValueError: too many values to unpack (expected 3)` (mesmo bug upstream de `compute_dist_auto` já contornado em `self_collision_cbf.py`).
   - Em `mode="c++"`, `robot.cpp_robot` retém o modelo de fábrica anterior a `configure_ur3e_rg2_project_collision_model` e não acompanha `update_ur3e_rg2_gripper_width`, gerando divergência de até **`64,15 mm`** (`link_3_obj_1`: `0,36680 m` vs `0,30265 m` real).
   - **Solução correta:** reutilizar o padrão de `self_collision_cbf.py` (`robot.jac_geo(q, "dh", mode="python")` + objetos de `link.col_objects` atualizados por `set_ani_frame` + `Utils.compute_dist`), que usa as **19 primitivas exatas do projeto** e a largura dinâmica da RG2.
2. **Singuralidade de `Cylinder.projection` no eixo de simetria:**
   - Inicializar `p_a_init` exatamente sobre o eixo local `x = y = 0` de um `Cylinder` produz `NaN` em `python` e `c++` GAP.
   - **Mitigação:** nunca usar o centro geométrico como semente; aplicar warm-start do ciclo anterior (ou semente deslocada do eixo) com retry automático se não finito.
3. **Fórmula exata do Jacobiano para distância GAP (`h > 0, eps > 0`):**
   - Pela formulação diferenciável (Gonçalves et al.), o gradiente é:
     $$J_d = \frac{(p_a - p_b)^T J_{p_a}}{d}, \quad J_{p_a} = J_{v,\text{link}} - [p_a - p_{\text{DH}}]_\times J_{\omega,\text{link}}$$
     dividindo por **`d`** (retornado por `compute_dist`), e **não** por `‖p_a - p_b‖` (quando `d_GAP != ‖p_a - p_b‖`, dividir por `‖p_a - p_b‖` erra o fator de escala em até 2×).
   - Validado por diferenças finitas centrais (`ε = 1e-4 rad`) nas 19 primitivas × 6 juntas:
     - `C++ GAP (h=10 mm, eps=5 mm)`: `max_err = 7,88e-4`, mediana `2,26e-4`.
     - `C++ GAP (h=20 mm, eps=10 mm)`: `max_err = 8,79e-4`, mediana `2,19e-4`.
     - `Python Eucl (0, 0)`: `max_err = 5,03e-4`, mediana `2,59e-4`.
4. **Dimensionamento de `(h_gap, eps_gap)` vs `d_safe = 5–10 mm`:**
   - A suavização GAP encolhe a distância efetiva em `~1,5–2× h_gap` e achata o gradiente quando a folga real cai abaixo de `~2× h_gap`:
     - Em folga real `5,0 mm`: `Eucl = 5,00 mm`, `GAP(1; 0,5 mm) = 1,96 mm (‖Δp‖ = 2,21 mm)`, `GAP(2; 1 mm) = 0,70 mm (‖Δp‖ = 0,30 mm)`, `GAP(5; 2 mm) = 0,22 mm (‖Δp‖ = 0,02 mm)`.
   - **Conclusão prática:** para `d_safe = 5–10 mm`, usar **`h_gap = 0,001 m, eps_gap = 0,0005 m`** (ou Euclidiano `h = 0, eps = 0`), nunca `h_gap >= 0,002 m` quando se espera recuperação em folgas de `3 mm`.
   - Em interpenetração física (`d_real <= 0`), `Utils.compute_dist` satura em `d = 0` (métrica não negativa); na faixa `0 < d < d_safe` (`h = d - d_safe < 0`, antes do contato físico), o gradiente é exato e recuperável.

---

## 2. Protótipo medido no `extreme_03` e recuperação com `h < 0`

### 2.1 Largada do `extreme_03` em `q0 = [0, -1,57, 0, -1,57, 0, 0]`

Mesa `h = 0,27 m`, `r = 0,08 m` em `[-0,19; 0,08]` cena (`[0,19; -0,08]` frame `base`), `d_safe = 10 mm`, `γ = 5,0 s⁻¹`, com todas as 4 CBFs ativas no OSQP:

| Backend | Par mais crítico | `d_min` (mm) | `h_min` (mm) | `‖J_d‖` | Status OSQP | `‖qdot‖` (rad/s) |
|---|---|---:|---:|---:|---|---:|
| **Analítico atual (esfera envolvente)** | `link_0_obj_0` | `+1,60` | **`-8,40`** | `0,0000` | **`primal infeasible` (cód. 3)** | `0,0000` |
| **UAIbot C++ Eucl `(0, 0)`** | `link_1_obj_0` | `+58,00` | `+48,00` | `0,0800` | **`solved` (cód. 1)** | `0,1832` |
| **UAIbot C++ GAP `(1; 0,5 mm)`** | `link_1_obj_0` | `+55,91` | `+45,91` | `0,0803` | **`solved` (cód. 1)** | `0,1832` |
| **UAIbot C++ GAP `(2; 1 mm)`** | `link_1_obj_0` | `+53,85` | `+43,85` | `0,0805` | **`solved` (cód. 1)** | `0,1832` |
| **UAIbot Python Eucl `(0, 0)`** | `link_1_obj_0` | `+58,00` | `+48,00` | `0,0806` | **`solved` (cód. 1)** | `0,1832` |

**Diagnóstico:** no `extreme_03`, a inviabilidade em `t = 0` era causada exclusivamente pela inflação de **`57,56 mm`** da esfera envolvente sobre o cilindro fixo da coluna (`link_0_obj_0`, cujo Jacobiano é identicamente nulo: `0·qdot >= +0,042`). Com a geometria exata do UAIbot, a folga real da coluna é **`+59,16 mm`** (`h = +49,16 mm`) e o QP é imediatamente viável.

### 2.2 Recuperação genuína com `h < 0` (`0 < d < d_safe`) sob comando nominal contra a mesa

Configuração `q_rec = [0,2454, -1,3714, -0,6957, -2,5679, 1,5873, 0,0]` (ponta da garra `link_5_obj_6` a `3,19 mm` do topo da mesa do `extreme_03`, `d_safe = 10 mm`), com velocidade nominal empurrando para baixo (`v_z = -0,08 m/s`, contra a mesa):

| Backend | Par crítico | `d_min` (mm) | `h_min` (mm) | `‖J_d‖` | OSQP | `hdot` obtido (exigido) | Trajetória `d_min` em 10 passos (0,20 s a 50 Hz) |
|---|---|---:|---:|---:|---|---:|---|
| **Analítico atual** | `link_5_obj_6` | `-4,21` | `-14,21` | — | **`primal infeasible`** | — | parada (`qdot = 0`) |
| **UAIbot C++ Eucl `(0, 0)`** | `link_5_obj_6` | `+3,20` | **`-6,80`** | `0,2596` | **`solved`** | `+0,0340` (`>= +0,0340`) | `3,20 → 3,87 → 4,48 → 5,03 → 5,53 → 5,97 → 6,37 → 6,74 → 7,06 → 7,35 → 7,62 mm` |
| **UAIbot C++ GAP `(1; 0,5 mm)`** | `link_5_obj_6` | `+0,75` | **`-9,25`** | `0,1779` | **`solved`** | `+0,0463` (`>= +0,0463`) | `0,75 → 1,83 → 2,67 → 3,40 → 4,05 → 4,63 → 5,16 → 5,64 → 6,07 → 6,46 → 6,81 mm` |

Em ambos os modos UAIbot, mesmo com a referência nominal empurrando contra a mesa, a CBF gera direção de recuperação exata e afasta a garra monotonicamente rumo a `d_safe = 10 mm`.

---

## 3. Custo por ciclo (ms) a 50 Hz (orçamento de `20,0 ms`) — N = 100 ciclos

| Configuração | 3 CBFs (mesa + cubo + `drop_box`) média / P95 (ms) | Autocolisão média (ms) | **Total 4 CBFs** média / P95 / max (ms) | Cabe em 50 Hz (`<= 20 ms`)? |
|---|---:|---:|---:|---|
| **Atual** (3 analíticas + autocolisão Python) | `10,03 / 10,70` | `32,07` | **`42,10`** | Não (~23,8 Hz) |
| UAIbot Python Eucl `(0, 0)` — ingênuo (`3× jac_geo` + `.copy()`) | `34,36 / 41,42` | `32,07` | `66,43` | Não |
| UAIbot C++ GAP `(2; 1 mm)` — ingênuo (`3× jac_geo` + `.copy()`) | `25,02 / 27,25` | `~6,90` | `~31,92` | Não |
| **UAIbot C++ Eucl `(0, 0)` — frame compartilhado + warm-start** | **`6,59 / 7,36`** | **`3,51`** | **`10,10 / 11,09 / 14,73`** | **Sim (~99 Hz)** |
| **UAIbot C++ GAP `(1; 0,5 mm)` — frame compartilhado + warm-start** | **`6,42 / 6,91`** | **`4,19`** | **`10,61 / 11,24 / 12,70`** | **Sim (~94 Hz)** |
| **UAIbot C++ GAP `(2; 1 mm)` — frame compartilhado + warm-start** | **`7,01 / 8,89`** | **`4,52`** | **`11,53 / 14,73 / 17,45`** | **Sim (~87 Hz)** |

*Nota:* no modo de frame compartilhado (`1× jac_geo` + `1× set_ani_frame` para as 19 primitivas reutilizáveis por ciclo, limpando `pc._frames = pc._frames[-1:]`), as 3 CBFs de obstáculos ficam **34–36% mais rápidas que o analítico atual** (`6,42–6,59 ms` vs `10,03 ms`), e incluir a migração da autocolisão para C++ derruba o ciclo completo das 4 CBFs de **`42,10 ms` para `10,10–10,61 ms`**, deixando **`9,4–9,9 ms`** de folga para OSQP (`~0,5 ms`) e overhead ROS 2.

---

## 4. Desenho de integração opt-in proposto (Etapa 2)

### 4.1 Parâmetros ROS / YAML (defaults preservados = comportamento atual)

Adicionar em `ur_cbf_control/config/cartesian_position.yaml`, `cartesian_position.launch.py`, `cartesian_position_test.py`, `manipulation_matrix.launch.py` e `headless_sim.py` (registrando no JSON experimental):

- `distance_backend`: `"analytic"` (padrão, preserva 100% dos cenários 01–03 e defaults validados) | `"uaibot"`.
- Sobrescritas opcionais por CBF (padrão `""` = herda `distance_backend`):
  - `cylinder_distance_backend`: `"" | "analytic" | "uaibot"`
  - `cube_distance_backend`: `"" | "analytic" | "uaibot"`
  - `drop_box_distance_backend`: `"" | "analytic" | "uaibot"`
- Parâmetros de ajuste do backend UAIbot (também aplicáveis à autocolisão via opt-in):
  - `uaibot_distance_mode`: `"auto"` (`"c++"` se `CPP_SO_FOUND=1`, fallback `"python"` com `h=0, eps=0`) | `"c++"` | `"python"`
  - `uaibot_distance_h`: `0.001` m (ou `0.0` para Euclidiano puro; validado `>= 0.0`, forçado `0.0` em modo Python)
  - `uaibot_distance_eps`: `0.0005` m (validado `>= 0.0`, forçado `0.0` em modo Python)
  - `uaibot_distance_tolerance`: `0.0005` m
  - `uaibot_distance_max_iterations`: `20`

### 4.2 Arquitetura modular proposta

1. **Novo módulo puro `ur_cbf_control/uaibot_distance_backend.py`:**
   - Classe `UaibotCollisionSceneCache`: mantém as 19 primitivas reutilizáveis do robô (sincronizadas quando `update_ur3e_rg2_gripper_width` alterar as poses da RG2!), calcula `jac_geo(..., "dh")` e `set_ani_frame` **uma única vez por passo `q`**, limpa `pc._frames`, gerencia warm-start por obstáculo (`table`, `cube`, `drop_box`, `self`) e aplica retry off-axis contra `NaN` de `Cylinder.projection`.
   - Funções puras `evaluate_uaibot_cylinder_distances(...)` e `evaluate_uaibot_box_distances(..., orientation=...)` retornando exatamente os mesmos dataclasses `CylinderObstacleDistances` e `BoxObstacleDistances` (compatibilidade total com `formulate_*_cbf`, `witness_visualization.py` e `cartesian_position_test.py`).
   - Opcionalmente, expor `mode` e cache compartilhado para `evaluate_uaibot_nonadjacent_distances` em `self_collision_cbf.py` (opt-in `self_collision_distance_mode:=python|auto|c++`, mantendo `"python"` como default até validação no container Jazzy).
2. **`UaibotKinematics` (`kinematics.py`):**
   - Instancia `UaibotCollisionSceneCache` sob demanda, invalida/atualiza o cache automaticamente em `update_gripper_width(...)`, e despacha `evaluate_cylinder_obstacle(..., backend=...)` e `evaluate_box_obstacle(..., backend=..., orientation=...)`.
3. **Observabilidade:**
   - Registrar `distance_backend`, `uaibot_distance_mode`, `uaibot_distance_h`, `uaibot_distance_eps` e tempos `evaluation_time_s` no JSON experimental e no resumo headless.

### 4.3 Plano de testes e validação (Etapas 2 e 3)

1. **Testes unitários sem ROS/Gazebo (`pytest ur_cbf_control/test/`):**
   - Paridade geométrica: `d_uaibot <= d_phys_surface` e `|SDF_primitiva(w1)| < 1e-4`, `|SDF_obstaculo(w2)| < 1e-4` para `Ball`, `Cylinder` e `Box` rotacionado.
   - Diferenças finitas do Jacobiano `J_d` para Euclidiano `(0, 0)` e GAP `(1 mm; 0,5 mm)` (< `1e-3`).
   - Regressão da singularidade no eixo do cilindro (nenhum `NaN` mesmo com semente em `x = y = 0`).
   - Regressão `extreme_03` em `q0` (analítico `primal infeasible` vs UAIbot `solved`) e recuperação `h < 0` em 10 passos.
   - Sincronização da abertura da RG2 no cache (`update_gripper_width` reflete imediatamente na distância do cubo/mesa).
   - Preservação de defaults (`distance_backend == "analytic"` não altera nenhum teste existente).
2. **Validação headless 10+3 (com `--resume` e escrita atômica):**
   - Rodar a suíte curada 10 robustos + 3 extremos em `results/headless_curated_uaibot_eucl.json` (`h=0, eps=0`) e `results/headless_curated_uaibot_gap.json` (`h=0,001, eps=0,0005`), comparando taxa de sucesso, `extreme_03` (agora viável na largada!), tempos simulados, `cube_verification` e `d_min` físico contra o baseline analítico (`10/10` robustos + `3/3` extremos).
3. **Validação no container Jazzy + Gazebo Harmonic:**
   - Confirmar `CPP_SO_FOUND=1` dentro da imagem `ur-cbf-jazzy:0.2.0`.
   - Executar `colcon test` + cenários 01, 02, 03 (com default `analytic` e com opt-in `distance_backend:=uaibot`) + `extreme_03` com `require_cube_verification:=true`, verificando frequência efetiva (`>= 50 Hz`), ausência de jitter nos witness points do RViz e sucesso físico do cubo.
