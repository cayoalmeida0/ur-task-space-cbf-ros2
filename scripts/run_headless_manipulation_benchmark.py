#!/usr/bin/env python3
"""Executor CLI do harness cinemático headless para cenários de manipulação UR CBF.

Exercita o laço real do pacote ``ur_cbf_control`` a 50 Hz sem ROS/Gazebo:
- ``UaibotKinematics`` (UR3e + RG2 corrigido);
- ``compute_qp_position_control`` com OSQP e restrições CBF
  (autocolisão, workspace, cilindro/mesa e cubo);
- integração cinemática de ``qdot`` sobre ``q`` para os waypoints
  cubo -> depósito (release height) -> HOME.

Exemplos:
  python3 scripts/run_headless_manipulation_benchmark.py --suite all --workers 4 --output results/headless_benchmark.json
  python3 scripts/run_headless_manipulation_benchmark.py --suite originals --original-gains 1.0 3.0
  python3 scripts/run_headless_manipulation_benchmark.py --suite matrix --matrix-gain 3.0
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sys
import time
from typing import Any, Sequence

REPO_ROOT = Path(__file__).resolve().parent.parent
CONTROL_PKG_ROOT = REPO_ROOT / "ur_cbf_ws" / "src" / "ur_cbf_control"
if str(CONTROL_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(CONTROL_PKG_ROOT))

import numpy as np
import osqp

from ur_cbf_control.headless_sim import (
    DEFAULT_INITIAL_JOINT_POSITIONS,
    DEFAULT_YAML_PATH,
    REPRESENTATIVE_MATRIX_INDICES,
    HeadlessRunConfig,
    build_original_scenarios,
    compute_run_config_fingerprint,
    load_cartesian_position_defaults,
    load_resumable_runs,
    run_headless_batch,
    select_representative_matrix_scenarios,
    summarize_batch,
    write_json_atomic,
    write_timeseries_csv_atomic,
)
from ur_cbf_control.scenario_matrix import (
    build_extreme_cbf_scenarios,
    build_validated_robust_scenarios,
    evaluate_scenario_reachability,
    generate_scenario_matrix,
    get_vertical_reach_geometry,
)
from ur_cbf_control.uaibot_distance_backend import (
    DEFAULT_DISTANCE_BACKEND,
    UaibotDistanceBackendError,
    resolve_distance_backend,
)


def _fmt_opt(value: float | None, fmt: str = ".4f") -> str:
    if value is None:
        return "-"
    return format(value, fmt)


def _print_table(title: str, results: Sequence[dict[str, Any]]) -> None:
    print(f"\n=== {title} ===")
    header = (
        f"{'scenario_id':46s} {'gain':>4s} {'ok':>4s} {'cube':>4s} {'wp':>3s} "
        f"{'t_sim':>7s} {'e_cube':>7s} {'e_drop':>7s} {'e_home':>7s} "
        f"{'h_sc':>8s} {'h_ws':>8s} {'h_cyl':>8s} {'h_cube':>8s} "
        f"{'qp_err':>6s} {'jsat%':>6s} {'reg':>7s} {'ori_tr':>7s}"
    )
    print(header)
    print("-" * len(header))
    for item in results:
        fe = item["final_errors"]
        cbf = item["cbf"]
        qp = item["qp"]
        jsat = item["joint_saturation"]
        ori = item["orientation_error"]
        reg = item.get("command_regularity") or {}
        cv = item.get("cube_verification")
        cv_tag = "-" if cv is None else ("PASS" if cv.get("passed") else "FAIL")
        print(
            f"{item['scenario_id'][:46]:46s} "
            f"{item['position_gain']:4.1f} "
            f"{'PASS' if item['success'] else 'FAIL':>4s} "
            f"{cv_tag:>4s} "
            f"{item['waypoints_reached']:>1d}/3 "
            f"{item['total_simulated_time_s']:7.2f} "
            f"{_fmt_opt(fe['cube_position_error_mm'], '.2f'):>7s} "
            f"{_fmt_opt(fe['drop_position_error_mm'], '.2f'):>7s} "
            f"{_fmt_opt(fe['home_position_error_mm'], '.2f'):>7s} "
            f"{_fmt_opt(cbf['self_collision']['h_min_m'], '.4f'):>8s} "
            f"{_fmt_opt(cbf['workspace']['h_min_m'], '.4f'):>8s} "
            f"{_fmt_opt(cbf['cylinder']['h_min_m'], '.4f'):>8s} "
            f"{_fmt_opt(cbf['cube']['h_min_m'], '.4f'):>8s} "
            f"{qp['infeasible_or_error_count']:6d} "
            f"{100.0 * jsat['saturated_fraction']:6.1f} "
            f"{_fmt_opt(reg.get('mean_dqdot_dt_rad_s2'), '.3f'):>7s} "
            f"{_fmt_opt(ori['max_after_cube_deg'], '.2f'):>7s}"
        )
        if not item["success"] and item.get("abort_reason"):
            print(f"   -> motivo: {item['abort_reason']}")


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Benchmark cinemático headless do controlador QP-CBF de manipulação."
    )
    parser.add_argument(
        "--suite",
        choices=("all", "originals", "matrix", "curated"),
        default="all",
        help="Conjunto de cenários a executar (padrão: all; 'curated' roda 10 robustos + extremos CBF).",
    )
    parser.add_argument(
        "--original-gains",
        type=float,
        nargs="+",
        default=[1.0, 3.0],
        help="Ganhos de posição testados nos 3 cenários originais (padrão: 1.0 3.0).",
    )
    parser.add_argument(
        "--matrix-gain",
        type=float,
        default=3.0,
        help="Ganho de posição testado na amostra da matriz (padrão: 3.0).",
    )
    parser.add_argument(
        "--matrix-indices",
        type=int,
        nargs="+",
        default=list(REPRESENTATIVE_MATRIX_INDICES),
        help="Índices (0-based) da matriz a executar.",
    )
    parser.add_argument(
        "--all-matrix",
        action="store_true",
        help="Executa todos os cenários da matriz (ignora --matrix-indices).",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=max(1, os.cpu_count() or 1),
        help="Número de processos paralelos (padrão: nº de CPUs).",
    )
    parser.add_argument(
        "--max-duration",
        type=float,
        default=None,
        help="Sobrescreve complex_max_control_duration (s) sem alterar o YAML.",
    )
    parser.add_argument(
        "--qp-time-limit",
        type=float,
        default=None,
        help=(
            "Sobrescreve qp_time_limit (s) do OSQP na execucao headless "
            "(util sob paralelismo para evitar preempcao de wall-clock; "
            "padrao: valor do YAML)."
        ),
    )
    parser.add_argument(
        "--intermediate-tolerance",
        type=float,
        default=None,
        help="Sobrescreve intermediate_waypoint_tolerance (m) sem alterar o YAML.",
    )
    parser.add_argument(
        "--intermediate-hold",
        type=float,
        default=None,
        help="Sobrescreve intermediate_hold_duration (s) sem alterar o YAML.",
    )
    parser.add_argument(
        "--couple-orientation-gains",
        action="store_true",
        help="Ativa couple_orientation_gains_to_position (opt-in).",
    )
    parser.add_argument(
        "--max-angular-speed",
        type=float,
        default=None,
        help="Ativa saturacao angular separada max_angular_speed em rad/s (opt-in).",
    )
    parser.add_argument(
        "--home-orientation-mode",
        choices=("target", "initial", "position_only"),
        default=None,
        help="Seleciona manipulation_home_orientation_mode (opt-in).",
    )
    parser.add_argument(
        "--orientation-error-mode",
        choices=("vee", "log"),
        default=None,
        help="Seleciona orientation_error_mode (opt-in: vee ou log).",
    )
    parser.add_argument(
        "--grasp-yaw-symmetry-pi",
        action="store_true",
        help=(
            "Ativa grasp_yaw_symmetry_pi (opt-in): escolhe entre yaw e yaw+pi a "
            "orientacao vertical mais curta em SO(3) para garras paralelas simetricas."
        ),
    )
    parser.add_argument(
        "--require-cube-verification",
        action="store_true",
        help=(
            "Ativa require_cube_verification (opt-in): reprova o cenario se a "
            "verificacao fisica do cubo falhar mesmo com sucesso cinematico."
        ),
    )
    parser.add_argument(
        "--distance-backend",
        default=None,
        help=(
            "Backend global de distancia das CBFs (exclusivamente 'uaibot'; "
            "'analytic' foi removido). Padrao YAML: uaibot."
        ),
    )
    parser.add_argument(
        "--cylinder-distance-backend",
        default=None,
        help="Sobrescrita opcional do backend da mesa ('' ou 'uaibot').",
    )
    parser.add_argument(
        "--cube-distance-backend",
        default=None,
        help="Sobrescrita opcional do backend do cubo ('' ou 'uaibot').",
    )
    parser.add_argument(
        "--drop-box-distance-backend",
        default=None,
        help="Sobrescrita opcional do backend da caixa ('' ou 'uaibot').",
    )
    parser.add_argument(
        "--self-collision-distance-mode",
        choices=("auto", "c++", "python"),
        default=None,
        help="Modo da autocolisao UAIbot no cache compartilhado (padrao YAML: auto).",
    )
    parser.add_argument(
        "--uaibot-distance-mode",
        choices=("auto", "c++", "python"),
        default=None,
        help="Modo de Utils.compute_dist no backend UAIbot (padrao YAML: auto).",
    )
    parser.add_argument(
        "--uaibot-distance-h",
        type=float,
        default=None,
        help="Parametro de suavizacao GAP h (m) no modo C++ (padrao YAML: 0.001).",
    )
    parser.add_argument(
        "--uaibot-distance-eps",
        type=float,
        default=None,
        help="Parametro de suavizacao GAP eps (m) no modo C++ (padrao YAML: 0.0005).",
    )
    parser.add_argument(
        "--curated-ids",
        nargs="+",
        default=None,
        help=(
            "Filtro opcional de scenario_id(s) quando --suite curated estiver ativo "
            "(ex.: robust_01_front_base extreme_01_workspace_boundary_blocked)."
        ),
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=None,
        help="Seed aleatória (padrão: valor do YAML).",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Caminho do arquivo JSON de saída resumida (gravado atomicamente a cada cenário).",
    )
    parser.add_argument(
        "--resume",
        action="store_true",
        help=(
            "Modo de retomada: lê --output existente e pula cenários já concluídos "
            "com exatamente a mesma configuração (config_fingerprint)."
        ),
    )
    parser.add_argument(
        "--record-timeseries",
        action="store_true",
        help=(
            "Opt-in (padrao desligado): registra serie temporal por passo "
            "(t, waypoint, erro_pos, h das 4 CBFs, ||qdot||, status QP, elevacao/garra) "
            "e salva CSV e JSON ao lado de --output."
        ),
    )
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(argv)
    wall_t0 = time.perf_counter()
    defaults = load_cartesian_position_defaults(DEFAULT_YAML_PATH)

    try:
        effective_global_backend = resolve_distance_backend(
            str(defaults.get("distance_backend", DEFAULT_DISTANCE_BACKEND))
            if args.distance_backend is None
            else str(args.distance_backend)
        )
        for override_val in (
            args.cylinder_distance_backend,
            args.cube_distance_backend,
            args.drop_box_distance_backend,
        ):
            if override_val is not None:
                resolve_distance_backend(effective_global_backend, str(override_val))
    except UaibotDistanceBackendError as error:
        raise SystemExit(f"Erro: {error}") from error

    try:
        import uaibot as ub

        uaibot_version = str(getattr(ub, "__version__", "unknown"))
    except ImportError:
        uaibot_version = "missing"

    def _make_config(scenario, gain: float) -> HeadlessRunConfig:
        return HeadlessRunConfig(
            scenario=scenario,
            position_gain=float(gain),
            intermediate_waypoint_tolerance=args.intermediate_tolerance,
            intermediate_hold_duration=args.intermediate_hold,
            couple_orientation_gains_to_position=(
                True if args.couple_orientation_gains else None
            ),
            max_angular_speed=args.max_angular_speed,
            manipulation_home_orientation_mode=args.home_orientation_mode,
            orientation_error_mode=args.orientation_error_mode,
            grasp_yaw_symmetry_pi=(True if args.grasp_yaw_symmetry_pi else None),
            require_cube_verification=(
                True if args.require_cube_verification else None
            ),
            distance_backend=args.distance_backend,
            cylinder_distance_backend=args.cylinder_distance_backend,
            cube_distance_backend=args.cube_distance_backend,
            drop_box_distance_backend=args.drop_box_distance_backend,
            self_collision_distance_mode=args.self_collision_distance_mode,
            uaibot_distance_mode=args.uaibot_distance_mode,
            uaibot_distance_h=args.uaibot_distance_h,
            uaibot_distance_eps=args.uaibot_distance_eps,
            record_timeseries=bool(args.record_timeseries),
            max_control_duration=args.max_duration,
            qp_time_limit=args.qp_time_limit,
            random_seed=args.seed,
        )

    configs: list[HeadlessRunConfig] = []
    original_count = 0
    extreme_specs = ()
    if args.suite in ("all", "originals"):
        originals = build_original_scenarios()
        for gain in args.original_gains:
            for scenario in originals:
                configs.append(_make_config(scenario, float(gain)))
        original_count = len(configs)

    if args.suite == "curated":
        robust_scenarios = build_validated_robust_scenarios()
        extreme_specs = build_extreme_cbf_scenarios()
        if args.curated_ids:
            wanted = set(args.curated_ids)
            robust_scenarios = tuple(
                sc for sc in robust_scenarios if sc.scenario_id in wanted
            )
            extreme_specs = tuple(
                ext for ext in extreme_specs if ext.scenario.scenario_id in wanted
            )
            found = {sc.scenario_id for sc in robust_scenarios} | {
                ext.scenario.scenario_id for ext in extreme_specs
            }
            missing = sorted(wanted - found)
            if missing:
                raise SystemExit(
                    f"Erro: --curated-ids contem ID(s) desconhecido(s): {', '.join(missing)}"
                )
        for scenario in robust_scenarios:
            configs.append(_make_config(scenario, float(args.matrix_gain)))
        original_count = len(configs)
        for ext in extreme_specs:
            configs.append(_make_config(ext.scenario, float(args.matrix_gain)))

    if args.suite in ("all", "matrix"):
        if args.all_matrix:
            matrix_scenarios = generate_scenario_matrix()
        else:
            matrix_scenarios = select_representative_matrix_scenarios(
                args.matrix_indices
            )
        for scenario in matrix_scenarios:
            configs.append(_make_config(scenario, float(args.matrix_gain)))

    reach_geom = get_vertical_reach_geometry(
        ur_type=str(defaults["ur_type"]),
        onrobot_type=str(defaults["onrobot_type"]),
    )
    extreme_by_global_idx = {
        original_count + i: ext for i, ext in enumerate(extreme_specs)
    }

    def _annotate_run(global_idx: int, cfg_item: HeadlessRunConfig, run_item: dict[str, Any]) -> dict[str, Any]:
        run_item["reachability"] = evaluate_scenario_reachability(
            cfg_item.scenario,
            geometry=reach_geom,
            home_orientation_mode=run_item.get("manipulation_home_orientation_mode", "target"),
        ).to_dict()
        if global_idx in extreme_by_global_idx:
            ext = extreme_by_global_idx[global_idx]
            run_item["extreme_expectation"] = {
                "expected_failure_mode": ext.expected_failure_mode,
                "expected_active_cbf": ext.expected_active_cbf,
                "reachability_expected_feasible": ext.reachability_expected_feasible,
                "rationale": ext.rationale,
            }
        return run_item

    fingerprints = [
        compute_run_config_fingerprint(cfg_item, defaults) for cfg_item in configs
    ]
    slots: list[dict[str, Any] | None] = [None] * len(configs)
    resumed_count = 0
    if args.resume and args.output is not None and args.output.exists():
        cached_runs = load_resumable_runs(args.output)
        for idx, (cfg_item, fp) in enumerate(zip(configs, fingerprints)):
            key = (cfg_item.scenario.scenario_id, fp)
            if key in cached_runs:
                slots[idx] = _annotate_run(idx, cfg_item, dict(cached_runs[key]))
                resumed_count += 1

    pending_indices = [idx for idx, item in enumerate(slots) if item is None]
    pending_configs = [configs[idx] for idx in pending_indices]

    def _build_payload(*, in_progress: bool, executed_this_run: int) -> dict[str, Any]:
        completed_runs = [item for item in slots if item is not None]
        completed_orig = [
            item for item in slots[:original_count] if item is not None
        ]
        completed_mat = [
            item for item in slots[original_count:] if item is not None
        ]
        summary_block: dict[str, Any] = {
            "overall": summarize_batch(completed_runs),
        }
        if args.suite == "curated":
            summary_block["robust_validated"] = (
                summarize_batch(completed_orig) if completed_orig else {}
            )
            summary_block["extreme_cbf"] = (
                summarize_batch(completed_mat) if completed_mat else {}
            )
        else:
            summary_block["originals_by_gain"] = (
                {
                    f"gain_{gain:.1f}": summarize_batch(
                        [
                            r
                            for r in completed_orig
                            if abs(r["position_gain"] - gain) < 1e-9
                        ]
                    )
                    for gain in args.original_gains
                }
                if completed_orig
                else {}
            )
            summary_block["matrix_sample"] = (
                summarize_batch(completed_mat) if completed_mat else {}
            )
        return {
            "schema_version": "headless_kinematic_benchmark_v1",
            "generated_at_utc": datetime.now(timezone.utc).isoformat(),
            "wall_time_total_s": round(time.perf_counter() - wall_t0, 3),
            "progress": {
                "completed": len(completed_runs),
                "total": len(configs),
                "resumed": resumed_count,
                "executed_this_run": executed_this_run,
                "in_progress": bool(in_progress),
            },
            "environment": {
                "python": sys.version.split()[0],
                "numpy": np.__version__,
                "osqp": str(getattr(osqp, "__version__", "unknown")),
                "uaibot": uaibot_version,
                "yaml_source": str(DEFAULT_YAML_PATH.relative_to(REPO_ROOT)),
                "command_rate_hz": float(defaults["command_rate"]),
                "initial_joint_positions_rad": list(DEFAULT_INITIAL_JOINT_POSITIONS),
                "random_seed": int(
                    defaults["random_seed"] if args.seed is None else args.seed
                ),
                "workers": int(args.workers),
                "qp_time_limit_override_s": args.qp_time_limit,
                "resume_enabled": bool(args.resume),
            },
            "cbf_coverage": {
                "self_collision": "enforced (UaibotKinematics.evaluate_self_collision + formulate_self_collision_cbf)",
                "workspace": "enforced (formulate_workspace_boundary_cbf)",
                "cylinder_table": "enforced (UaibotKinematics.evaluate_cylinder_obstacle + formulate_cylinder_obstacle_cbf)",
                "cube_box": "enforced (UaibotKinematics.evaluate_box_obstacle + formulate_box_obstacle_cbf; pose cinematica do cubo acompanha TCP no WP1 e repousa em z=0.025m no WP2)",
                "excluded_physics": "Sem dinamica de corpo rigido, contato/atrito dos dedos, gravidade ou atraso de atuador do Gazebo; planta e integrador cinematico exato q_{k+1}=q_k+qdot_k*dt a 50 Hz.",
            },
            "summary": summary_block,
            "runs": completed_runs,
        }

    executed_this_run = 0
    if resumed_count > 0:
        print(
            f"Retomada ativa ({args.output}): {resumed_count}/{len(configs)} cenário(s) "
            f"reaproveitado(s); {len(pending_configs)} pendente(s).",
            flush=True,
        )

    if pending_configs:
        print(
            f"Executando {len(pending_configs)}/{len(configs)} simulações headless a "
            f"{defaults['command_rate']} Hz com {args.workers} worker(s)...",
            flush=True,
        )

        def _on_complete(
            local_idx: int,
            cfg_item: HeadlessRunConfig,
            run_item: dict[str, Any],
        ) -> None:
            nonlocal executed_this_run
            global_idx = pending_indices[local_idx]
            ts_rows = run_item.pop("timeseries", None)
            annotated = _annotate_run(global_idx, cfg_item, run_item)
            if args.record_timeseries and ts_rows is not None and args.output is not None:
                ts_dir = args.output.parent / f"{args.output.stem}_timeseries"
                csv_path = write_timeseries_csv_atomic(
                    ts_dir / f"{annotated['scenario_id']}.csv",
                    ts_rows,
                )
                json_ts_path = write_json_atomic(
                    ts_dir / f"{annotated['scenario_id']}.json",
                    {
                        "scenario_id": annotated["scenario_id"],
                        "distance_backend": annotated.get("distance_backend"),
                        "success": annotated["success"],
                        "abort_reason": annotated.get("abort_reason"),
                        "waypoints": annotated.get("waypoints"),
                        "samples": len(ts_rows),
                        "timeseries": ts_rows,
                    },
                )
                annotated["timeseries_samples"] = len(ts_rows)
                annotated["timeseries_csv"] = str(csv_path)
                annotated["timeseries_json"] = str(json_ts_path)
            elif ts_rows is not None:
                annotated["timeseries_samples"] = len(ts_rows)
                annotated["timeseries"] = ts_rows
            slots[global_idx] = annotated
            executed_this_run += 1
            completed_now = sum(1 for item in slots if item is not None)
            saved_suffix = ""
            if args.output is not None:
                write_json_atomic(
                    args.output,
                    _build_payload(
                        in_progress=completed_now < len(configs),
                        executed_this_run=executed_this_run,
                    ),
                )
                saved_suffix = f" [salvo atomicamente em {args.output}]"
            status_tag = "PASS" if annotated["success"] else "FAIL"
            cv_info = annotated.get("cube_verification")
            cv_suffix = (
                ""
                if cv_info is None
                else f" | cube_ver={'PASS' if cv_info.get('passed') else 'FAIL'}"
            )
            reason_suffix = (
                f" ({annotated['abort_reason']})"
                if (not annotated["success"] and annotated.get("abort_reason"))
                else ""
            )
            print(
                f"  [{completed_now}/{len(configs)}] {annotated['scenario_id']} | "
                f"{status_tag}{cv_suffix} | wp={annotated['waypoints_reached']}/3 | "
                f"t_sim={annotated['total_simulated_time_s']:.2f}s | "
                f"wall={annotated['wall_time_s']:.1f}s{reason_suffix}{saved_suffix}",
                flush=True,
            )

        run_headless_batch(
            pending_configs,
            max_workers=args.workers,
            on_scenario_complete=_on_complete,
        )
    else:
        print(
            f"Todos os {len(configs)} cenários já estavam concluídos em {args.output}; "
            "nenhuma simulação adicional necessária.",
            flush=True,
        )

    all_results = [item for item in slots if item is not None]
    original_results = [item for item in slots[:original_count] if item is not None]
    matrix_results = [item for item in slots[original_count:] if item is not None]

    if args.suite == "curated":
        _print_table(
            f"Conjunto robusto validado ({len(original_results)} cenários, ganho={args.matrix_gain:.1f})",
            original_results,
        )
        _print_table(
            f"Cenários extremos CBF ({len(matrix_results)} cenários, ganho={args.matrix_gain:.1f})",
            matrix_results,
        )
    else:
        if original_results:
            for gain in args.original_gains:
                subset = [
                    r for r in original_results if abs(r["position_gain"] - gain) < 1e-9
                ]
                _print_table(f"Cenários originais 01-03 (ganho={gain:.1f})", subset)
        if matrix_results:
            _print_table(
                f"Amostra representativa da matriz ({len(matrix_results)} cenários, ganho={args.matrix_gain:.1f})",
                matrix_results,
            )

    payload = _build_payload(in_progress=False, executed_this_run=executed_this_run)
    if args.output is not None:
        write_json_atomic(args.output, payload)
        print(f"\nResumo JSON consolidado (atômico) em: {args.output}")
    else:
        print("\nResumo agregado:")
        print(json.dumps(payload["summary"], indent=2, ensure_ascii=False))

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
