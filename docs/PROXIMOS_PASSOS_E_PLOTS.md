# Próximos passos, plots e revisão do texto — dez/2026

Investigação sem alteração de código de controle e sem push. Branch analisada:
`feature/distancias-diferenciaveis`; marco funcional preservado em
`marco-funcional-gazebo-2026-12-17` (tag/branch). Texto da dissertação lido do
repositório privado `cayoalmeida0/Disserta-o-de-Mestrado---v1` (TeX, atualizado
em 19/10/2026; leitura via GitHub, sem alteração naquele repo). Revisão por
pares entre IAs: Codex e Antigravity leram o texto real e os docs do repo de
código; convergências e divergências estão na seção 3.

## Resumo executivo

O trabalho experimental está maduro; o texto está atrás dele. Já há evidência
para fechar a dissertação sem mudança de rota: 10 cenários robustos + 3
extremos headless, representantes no Gazebo com verificação física do cubo e
backend UAIbot de distâncias diferenciáveis opt-in em todas as CBFs. O que
falta é sobretudo **transformar evidência em texto e figuras** (capítulo de
resultados, conclusão, resumo — hoje inexistentes/placeholder), uma comparação
pareada completa analytic × Euclidiano × GAP, e métricas de tempo real do nó
completo. Robô real é o item de maior impacto externo, mas também o de maior
esforço/risco; se não ocorrer, objetivos/escopo devem ser realinhados para
"arquitetura preparada para hardware, validada em simulação".

## 1. Lacunas e recomendações priorizadas (impacto × esforço)

O que os docs/results atuais já cobrem bem: configuração opt-in consolidada e
diagnósticos (`ROBUSTEZ_VELOCIDADE_BENCHMARK.md`), viabilidade/custo do backend
UAIbot e recuperação com h<0 (`DISTANCIAS_DIFERENCIAVEIS_ETAPA1.md`), benchmark
10+3 analytic × GAP (`...ETAPA2.md`), roteiro Gazebo, verificação física do
cubo, simetria π da garra, HOME `position_only`, saturação separada
translação/rotação. JSONs em `results/` trazem por cenário: tempos por fase,
erros finais, h_min por CBF, estatísticas do QP e verificação do cubo — mas
**não** séries temporais h(t)/q̇(t) (só agregados), o que limita os plots
temporais (ver seção 2).

| # | Recomendação | Impacto | Esforço | Observação |
|---|---|---|---|---|
| 1 | Escrever Cap. Resultados + Conclusão + Resumo/Abstract a partir dos docs/JSONs | Muito alto | Médio | Hoje só há Cap. 1–4; resumo é placeholder |
| 2 | Separar critérios: segurança (h, violações) × sucesso cinemático × manipulação física | Muito alto | Baixo | Evita leitura errada do 1/10 do GAP (falha só em `lifted_from_table`) |
| 3 | Rodar Euclidiano UAIbot (h=0,eps=0) nos 10+3 → comparação A/B/C pareada | Muito alto | Baixo | Isola geometria exata × suavização GAP |
| 4 | Reavaliar analytic com `require_cube_verification` nos 10 (hoje só 3+2) | Alto | Baixo | Comparação física simétrica |
| 5 | Resolver margem `lifted_from_table` no GAP: `cylinder_safe_distance:=0.015` ou limiar 5 mm, declarando a escolha | Alto | Baixo | Elevação 6,4–6,6 mm vs mínimo 10 mm; sem inflação da esfera |
| 6 | Instrumentar séries temporais (h_i(t), erro, q̇, Δq̇, status QP) num run representativo por backend | Muito alto | Médio | Pré-requisito dos plots P0 da dissertação |
| 7 | Latência do nó completo no container: P50/P95/P99, % ciclos >20 ms, idade do estado, fallback | Alto | Médio | Microbenchmark (10,1–10,6 ms) não prova 50 Hz sustentado; `qp_time_limit=1.0 s` do headless é diagnóstico offline |
| 8 | Gazebo pareado dos restantes robustos (02,03,05–09) ao menos analytic; extremos já vistos | Alto | Médio | Hoje Gazebo: robust 01/04/10 + extremos 01–03 |
| 9 | Repetições/perturbações: N repetições com perturbação de pose inicial/cubo em subconjunto; IC/bootstrap | Alto | Médio | 10/10 é suíte curada, não estimativa de robustez geral |
| 10 | HOME lento robust_04 (~46 s no retorno Gazebo): diagnosticar CBF ativa e, se simples, ganho/orientação de retorno | Médio | Médio | Não bloqueia; documentar como limitação se não corrigir |
| 11 | Auditoria stale state/solução: já há watchdog e comando nulo; falta teste/registro quantitativo (ocorrências, fallback da pose do cubo) | Médio | Baixo | Codex levantou fallback 0,25 s da pose dinâmica |
| 12 | Manter robust_05 original como caso adversarial (equilíbrio local) na dissertação | Alto | Baixo | Evidência de limite de controlador reativo local |
| 13 | Robô real UR3e/UR5e: ensaio mínimo seguro (sem contato, depois pick-and-place) | Muito alto | Alto | Decisão de escopo; alternativa: realinhar objetivos |
| 14 | Versionar `results/*.json` finais + script de figuras como pacote de reprodutibilidade | Alto | Baixo | Hoje results/ é local/gitignored |

Não recomendado agora: MPC, MoveIt, planejamento global, ML, nova arquitetura
(convergência Codex+Antigravity).

## 2. Plano de plots/figuras

Gerados agora a partir dos JSONs existentes, em `docs/figuras/` (matplotlib,
script reprodutível a consolidar junto ao pacote de resultados):

| Figura | Mostra | Origem |
|---|---|---|
| `fig01_tempos_cenarios.png` | Tempo por cenário robusto, analytic × GAP (médias 33,73 s × 33,54 s) | `headless_curated_10plus3_final.json`, `..._uaibot_gap.json` |
| `fig02_hmin_cbf.png` | h_min (mm) por CBF e cenário, linha zero | idem, campo `cbf.*.h_min_m` |
| `fig03_erros_waypoint.png` | Erro final (mm, log) cube/drop/home | idem, `waypoints[].final_position_error_mm` |
| `fig04_elevacao_cubo.png` | Elevação do cubo GAP 6,4–10,1 mm vs mínimo 10 mm | `cube_verification...lifted_from_table` |
| `fig05_extremos.png` | Erro retido nos extremos; extreme_03 analytic inviável em t=0 vs GAP equilíbrio | `abort_reason` dos extremos |
| `fig06_tempo_fases.png` | Tempo empilhado cube/drop/home (GAP) | `waypoints[].duration_s` |
| `fig07_mapa_cenarios.png` | Mapa XY das posições do cubo (robustos × extremos) | `scenario_params.cube_position_scene` |

Figuras ainda necessárias (exigem instrumentação/logs novos ou capturas):
P0 — h_i(t) das 4 CBFs com fases da tarefa e linha zero; distância geométrica
comum d(t) pareada A/B/C (métrica comum, não h de escalas distintas);
elevação do cubo + abertura RG2 vs tempo; extreme_03 antes/depois (d, ‖∇d‖,
status QP); arquitetura ROS 2 (diagrama); modelo geométrico 19 primitivas;
mosaico Gazebo/RViz dos cenários. P1 — ECDF/boxplot de latência vs 20 ms;
regularidade do comando ‖Δq̇‖/Δt; sensibilidade a (h_gap, eps); witness points
na superfície (antes/depois da correção de 57,6 mm).

Tabelas: configuração experimental completa; 13 cenários; resultados pareados
A/B/C; headless × Gazebo; sensibilidade; taxonomia de falhas.

## 3. Artigo/dissertacão: revisão do texto real

Estado do repo TeX (19/10/2026): abnTeX2/PPGEE-UFMG, 4 capítulos escritos
(Introdução, Revisão, Referencial, Metodologia — este já com seções de
cenários, métricas e comparação de distâncias), 43 entradas .bib em 3 arquivos,
**0 figuras, 1 tabela**, sem capítulo de resultados/conclusão, resumo/abstract
placeholder. Ou seja: o texto descreve o plano de comparação que os resultados
de dez/2026 já executaram — a atualização principal é fechar o arco.

Convergências Codex × Antigravity:
- Pronto para qualificação; não pronto para defesa final nem artigo sem
  resultados quantitativos no texto.
- Desalinhamento objetivos×evidência no robô real: executar ou rebaixar para
  hardware-ready validado em simulação.
- Comparação de distâncias precisa de métrica geométrica comum e calibração
  justa (escala de h/γ difere entre formulações; esfera envolvente enviesa).
- Faltam figuras/tabelas essenciais (arquitetura, modelo geométrico, séries
  temporais, latência) e tabela de parâmetros.
- Ameaças: seleção curada de cenários, headless×Gazebo, amostragem 50 Hz sem
  margem amostrada, janela de contato do cubo (descontinuidade), workspace só
  no TCP, caixa apenas diagnóstica, fallback da pose do cubo.
- Não ampliar arquitetura; concentrar em evidência controlada.

Divergências/ênfases: Codex enfatiza os achados "nas falhas" (falsa
inviabilidade do extreme_03, equilíbrio do robust_05 original, elevação
dependente do conservadorismo) como núcleo científico e pede Euclidiano como
terceiro braço; Antigravity enfatiza formalização da equivalência de
parâmetros (η/γ) e ablation como pré-condição de artigo. Ambos concordam que
artigo competitivo = estudo controlado da representação de proximidade na
mesma arquitetura CBF-QP, com hipótese verificável por métrica.

Estrutura sugerida do Cap. Resultados: 5.1 protocolo e critérios (segurança ×
tarefa × manipulação); 5.2 robustos A/B/C; 5.3 extremos e recuperação;
5.4 Gazebo × headless; 5.5 custo computacional/tempo real; 5.6 discussão e
ameaças. Docs do repo de código já fornecem quase todo o conteúdo numérico;
falta redação, figuras temporais e a comparação Euclidiano. Nenhuma referência
nova foi inventada nesta revisão; .bib existente deve ser conferido entrada a
entrada antes da submissão (há notas de auditoria bibliográfica no repo TeX).

## 4. README

Atualizado nesta entrega (seção "Estado atual — dez/2026", branches, 10+3,
backend opt-in, como reproduzir, links aos docs novos), preservando a estrutura
e o conteúdo válido anterior.
