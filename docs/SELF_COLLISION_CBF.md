# CBF cinemática de autocolisão

## Escopo desta primeira formulação

O sistema cinemático comandado pelo projeto é

\[
\dot q = u,
\]

em que `u` é publicado como velocidade articular. Para cada par não adjacente
de objetos geométricos, `k`, definimos a distância de superfície
\(d_k(q)\), a margem de segurança \(d_{safe}>0\) e a função barreira

\[
h_k(q) = d_k(q)-d_{safe}.
\]

O conjunto seguro do par é \(\mathcal C_k=\{q:h_k(q)\geq 0\}\). Usando a
função de classe K linear \(\alpha(h)=\gamma h\), com \(\gamma>0\), a CBF de
grau relativo um é

\[
\dot h_k(q,u)+\gamma h_k(q)\geq0,
\]

ou, diretamente na variável do QP,

\[
J_{d,k}(q)u\geq-\gamma\left(d_k(q)-d_{safe}\right),
\qquad J_{d,k}=\frac{\partial d_k}{\partial q}.
\]

O QP cartesiano passa a ser

\[
\begin{aligned}
\min_u\quad &\frac12\lVert J_vu-v\rVert^2
             +\frac12\lambda^2\lVert u\rVert^2\\
\text{sujeito a}\quad
             &-\dot q_{max}\leq u\leq\dot q_{max},\\
             &J_{d,k}u\geq-\gamma h_k,\quad k=1,\ldots,m.
\end{aligned}
\]

Quando \(h_k=0\), a restrição proíbe velocidade de aproximação. Quando o
estado começa fora do conjunto seguro, \(h_k<0\), ela exige uma velocidade de
separação proporcional à violação. Se as restrições geométricas e articulares
forem incompatíveis, o QP é inviável e o nó publica comando nulo; esta primeira
revisão não introduz variável de relaxação.

## Pares considerados

O backend do projeto percorre objetos presos a elos separados por pelo menos um
elo intermediário; pares adjacentes são excluídos, pois seus volumes se
sobrepõem por construção. Para cada par, usa `UAIbot.Utils.compute_dist` por
meio do cache compartilhado `UaibotCollisionSceneCache` (padrão `auto`, C++ com
warm-start e parâmetros `uaibot_distance_h`/`uaibot_distance_eps` para GAP ou
Euclidiano; modo `python` disponível como fallback Euclidiano) e monta o
Jacobiano da distância a partir dos pontos testemunha e dos Jacobianos DH.
Todos os pares são mantidos, sem limiar de ativação, para não alterar
silenciosamente o conjunto de segurança entre amostras.

Esse avaliador substitui somente o invólucro `Robot.compute_dist_auto` do UAIbot
1.2.7. Nessa revisão, `Utils.compute_dist` documenta e retorna quatro valores,
mas `_compute_dist_auto_python` tenta desempacotar três. O projeto trata
explicitamente os quatro valores e mantém o wheel instalado sem modificações.

O projeto valida inicialmente as 19 primitivas da fábrica UR3e do UAIbot 1.2.7.
Em seguida, substitui somente a geometria distal, resultando em um modelo com 15
objetos. As 13 primitivas do braço partem da fábrica; nesta revisão, os origins
URDF usam `z=0,115 m` em `c11`, `x=y=0; z=0,0415 m` em `c21`,
`z=0,027 m` em `c22`, `x=-0,2121 m; z=0,025 m` em `c23` e
`x=y=0; z=-0,020 m` em `c31`. Em `c32`, usam `x=y=0`,
`z=-0,0011 m` e comprimento `0,0945 m`; em `c41`, `z=-0,027 m`;
em `c42`, `x=y=z=0`; preservam `c51`; e usam
`x=0,0011 m; y=-0,026 m; z=-0,030 m` em `c52`. As rotações permanecem
originais. Os seis objetos da garra genérica são removidos e substituídos por
dois volumes da RG2: um cilindro e uma esfera terminal.

As matrizes do braço, relativas aos frames DH, foram convertidas para os frames
dos elos da descrição oficial Jazzy por transformações rígidas constantes. A
cópia visual aplica as transformações rígidas necessárias para expressar as
matrizes DH nos frames dos elos URDF. Os ajustes são aplicados simultaneamente
à tabela matemática e ao Xacro. Em `c31/c32`, a rotação fixa `Rx(pi/2)` faz as
componentes `y/z` do frame DH corresponderem a `z/-y` no frame URDF. Em
`c41/c42`, `Rx(-pi/2)` faz essas componentes corresponderem a `-z/y`. O cilindro
da RG2 usa raio `0,048 m`, comprimento `0,110 m` e centro em `z=0,050 m`; a
esfera terminal usa raio `0,090 m` e centro em `z=0,165 m`. Esses mesmos valores
são anexados ao último elo do modelo UAIbot. Assim, a cena transparente e os
cálculos de `d_k(q)` e `J_{d,k}(q)` usam a mesma geometria versionada.

Os dois pontos testemunha retornados para cada par também são preservados no
resultado da avaliação. O nó de ensaio pode publicá-los como `MarkerArray` em
`/self_collision/witness_markers`, usando esferas nos pontos e um segmento entre
eles. O modo `closest` exibe somente o par de menor distância; `all` exibe todos
os pares usados na CBF; e `off` limpa os marcadores. Essa visualização não altera
a matriz de restrições nem o comando calculado pelo QP.

O código da dependência instalada não é alterado. A substituição ocorre após
`Robot.create_ur_ur3e()` por meio dos objetos de cada `Link`. Antes e depois da
troca, o adaptador verifica contagem, tipo, matriz e dimensões; qualquer
divergência interrompe o controlador. A CBF corrigida está habilitada somente
para o conjunto `ur3e + rg2`; outros modelos são recusados em `monitor` e
`enforce` até possuírem geometria própria.

### Ajuste dos volumes do braço

A tabela `UR3E_UAIBOT_PRIMITIVES` é o contrato imutável da dependência fixada.
`UR3E_RG2_PROJECT_PRIMITIVES`, no módulo
`ur_cbf_control/uaibot_collision_model.py`, contém cópias independentes das 13
primitivas e explicita os ajustes de translação da revisão. Qualquer ajuste
futuro deverá ser aplicado também ao Xacro e acompanhado de justificativa
dimensional. Os testes de regressão verificam origens, orientações, tipos e
dimensões antes da publicação.

Por isso o parâmetro padrão é `self_collision_cbf_mode: off`. O fluxo correto é
primeiro executar `monitor`, comparar o par e a distância mínima com a cena e
medir o custo computacional. O modo `enforce` existe para testes controlados,
mas não deve ser levado ao robô real antes da validação dimensional da geometria.

## Parâmetros iniciais

| Parâmetro | Padrão | Unidade | Função |
|---|---:|---:|---|
| `self_collision_cbf_mode` | `off` | — | `off`, `monitor` ou `enforce` |
| `self_collision_safe_distance` | `0.03` | m | distância mínima de superfície |
| `self_collision_cbf_gain` | `5.0` | s⁻¹ | taxa mínima de recuperação da barreira |
| `self_collision_distance_tolerance` | `5e-4` | m | tolerância do cálculo de distância |
| `self_collision_distance_max_iterations` | `20` | — | iterações máximas por par |
| `self_collision_excluded_pairs` | `[link_3_obj_1__link_5_obj_0, link_2_obj_2__link_4_obj_1, link_3_obj_0__link_5_obj_0, link_2_obj_2__link_4_obj_0]` | — | pares estruturais permitidos, removidos da avaliação e do QP |

Os valores são pontos de partida experimentais, não garantias certificadas. A
taxa de controle real, o erro geométrico, a discretização e a velocidade máxima
devem entrar na escolha final da margem.

## Hipóteses e limitações

- A derivação de invariância é contínua no tempo. O controlador real é
  amostrado; a margem final deve incluir o deslocamento possível entre amostras,
  atraso de comunicação e erro do modelo.
- O Jacobiano fornecido pelo UAIbot corresponde aos pontos testemunha locais da
  distância. A função é apenas localmente/pedaço a pedaço diferenciável quando
  a característica geométrica mais próxima muda.
- A CBF é rígida. Não há folga que esconda violação; incompatibilidade entre
  separação e limites articulares resulta em parada segura.
- `monitor` mede custo e coerência, mas não demonstra invariância. `enforce`
  também não constitui certificação enquanto a geometria e a implementação
  amostrada não forem validadas.

## Referências

- A. D. Ames et al., *Control Barrier Function Based Quadratic Programs for
  Safety Critical Systems*, IEEE TAC, 2017.
  [DOI 10.1109/TAC.2016.2638961](https://doi.org/10.1109/TAC.2016.2638961).
- C. Khazoom et al., *Humanoid Self-Collision Avoidance Using Whole-Body
  Control with Control Barrier Functions*, 2022.
  [arXiv:2207.00692](https://arxiv.org/abs/2207.00692).
- UAIbot, implementação de `compute_dist_auto` cuja incompatibilidade de
  desempacotamento é contornada pelo projeto.
  [Fonte fixada no commit 1acb5ed](https://github.com/UAIbot/UAIbotPy/blob/1acb5ed637738aca4ea05945e6c065c3757bc13d/uaibot/robot/_compute_dist_auto.py).
- UAIbot, implementação pública de `Utils.compute_dist` usada para as distâncias
  diferenciáveis.
  [Fonte fixada no commit 1acb5ed](https://github.com/UAIbot/UAIbotPy/blob/1acb5ed637738aca4ea05945e6c065c3757bc13d/uaibot/utils/utils.py).
- Universal Robots, parâmetros físicos oficiais do UR3e, incluindo
  `elbow_offset: 0.027`.
  [Descrição ROS 2 Jazzy, commit 3924298](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/39242984dc8d1fff9584c922c17c69c58df3591d/config/ur3e/physical_parameters.yaml).
