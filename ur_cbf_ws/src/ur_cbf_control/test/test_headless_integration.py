"""Testes unitarios rapidos e teste de integracao lenta do harness headless."""

from __future__ import annotations

import ast
import importlib.util
import json
import os
from pathlib import Path
import re

import pytest

from ur_cbf_control.headless_sim import (
    DEFAULT_YAML_PATH,
    REPRESENTATIVE_MATRIX_INDICES,
    HeadlessRunConfig,
    build_original_scenarios,
    compute_run_config_fingerprint,
    load_cartesian_position_defaults,
    load_resumable_runs,
    run_headless_batch,
    run_headless_scenario,
    select_representative_matrix_scenarios,
    summarize_batch,
    write_json_atomic,
)
from ur_cbf_control.scenario_matrix import validate_manipulation_scenario

LAUNCH_DIR = Path(__file__).resolve().parent.parent / "launch"


def _extract_launch_arguments(path: Path) -> dict[str, str]:
    """Extrai o dicionario ``arguments`` de um launcher sem importar ``launch``."""

    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "arguments":
                    return ast.literal_eval(node.value)
    raise AssertionError(f"Nao encontrou dicionario arguments em {path}")


def test_original_scenarios_match_launch_files_exactly():
    originals = build_original_scenarios()
    assert len(originals) == 3
    launch_files = (
        LAUNCH_DIR / "manipulation_scenario_01.launch.py",
        LAUNCH_DIR / "manipulation_scenario_02.launch.py",
        LAUNCH_DIR / "manipulation_scenario_03.launch.py",
    )
    for scenario, launch_path in zip(originals, launch_files):
        expected = _extract_launch_arguments(launch_path)
        actual = scenario.to_control_launch_arguments()
        for key, exp_val in expected.items():
            assert key in actual, f"Chave ausente {key} em {scenario.scenario_id}"
            if re.match(r"^-?\d+(\.\d+)?$", exp_val):
                assert float(actual[key]) == pytest.approx(float(exp_val))
            elif exp_val.startswith("[") and exp_val.endswith("]"):
                exp_list = ast.literal_eval(exp_val)
                act_list = ast.literal_eval(actual[key])
                assert act_list == pytest.approx(exp_list) if isinstance(exp_list[0], (int, float)) else act_list == exp_list
            else:
                assert actual[key] == exp_val


def test_representative_matrix_sample_covers_edges_and_factors():
    sample = select_representative_matrix_scenarios()
    assert len(sample) == len(REPRESENTATIVE_MATRIX_INDICES)
    assert len(sample) >= 12
    edge_items = [item for item in sample if item.category == "workspace_edge"]
    grid_items = [item for item in sample if item.category == "grid"]
    assert len(edge_items) == 6
    assert len(grid_items) >= 6
    for item in sample:
        validate_manipulation_scenario(item)
    # Verifica cobertura de todas as alturas, yaws e drops da grade.
    assert {round(item.cylinder_height, 3) for item in grid_items} == {0.12, 0.18, 0.24}
    assert len({round(item.manipulation_grasp_yaw, 4) for item in grid_items}) == 2
    assert len({item.drop_position for item in grid_items}) == 2


def test_yaml_defaults_are_preserved():
    defaults = load_cartesian_position_defaults(DEFAULT_YAML_PATH)
    assert defaults["position_gains"] == [1.0, 1.0, 1.0]
    assert defaults["challenging_position_gains"] == [0.0, 0.0, 0.0]
    assert defaults["position_tolerance"] == pytest.approx(0.001)
    assert defaults["intermediate_waypoint_tolerance"] == pytest.approx(0.0)
    assert defaults["command_rate"] == pytest.approx(50.0)
    assert defaults["require_cube_verification"] is False
    assert defaults["cube_verification_drop_xy_tolerance"] == pytest.approx(0.010)
    assert defaults["cube_verification_min_stable_duration"] == pytest.approx(1.0)
    assert defaults["cube_verification_max_stable_displacement"] == pytest.approx(0.002)


def test_headless_smoke_short_horizon_exercises_all_cbfs():
    pytest.importorskip("uaibot")
    scenario = build_original_scenarios()[0]
    result = run_headless_scenario(
        HeadlessRunConfig(
            scenario=scenario,
            position_gain=1.0,
            max_control_duration=0.20,  # 10 passos a 50 Hz (~0.4s wall time)
        )
    )
    assert result["scenario_id"] == "manipulation_scenario_01_base"
    assert result["control_steps"] == 10
    assert result["qp"]["solve_count"] == 10
    assert result["qp"]["infeasible_or_error_count"] == 0
    for family in ("self_collision", "workspace", "cylinder", "cube"):
        assert result["cbf"][family]["mode"] == "enforce"
        assert result["cbf"][family]["h_min_m"] is not None
        assert result["cbf"][family]["evaluated_steps"] == 10
    assert result["require_cube_verification"] is False
    cv = result["cube_verification"]
    assert cv["passed"] is False
    assert set(cv["criteria"].keys()) == {
        "lifted_from_table",
        "tracked_tcp_during_transport",
        "released_in_drop_box",
    }
    assert cv["transport_samples"] == 0
    assert cv["post_release_samples"] == 0
    summary = summarize_batch([result])
    assert summary["total_runs"] == 1
    assert summary["failure_count"] == 1  # timeout proposital de 0.20s
    assert summary["cube_verification_pass_count"] == 0


@pytest.mark.slow
@pytest.mark.skipif(
    os.environ.get("UR_CBF_RUN_SLOW_TESTS") != "1",
    reason="Integracao cinematica lenta; defina UR_CBF_RUN_SLOW_TESTS=1 para executar.",
)
def test_headless_scenario_01_baseline_completes():
    pytest.importorskip("uaibot")
    scenario = build_original_scenarios()[0]
    result = run_headless_scenario(
        HeadlessRunConfig(
            scenario=scenario,
            position_gain=1.0,
        )
    )
    assert result["success"] is True
    assert result["waypoints_reached"] == 3
    assert result["final_errors"]["home_position_error_mm"] <= 1.0
    assert result["final_errors"]["cube_position_error_mm"] <= 2.0
    assert result["final_errors"]["drop_position_error_mm"] <= 2.0


def test_config_fingerprint_is_deterministic_and_sensitive_to_changes():
    scenario = build_original_scenarios()[0]
    cfg_a = HeadlessRunConfig(
        scenario=scenario,
        position_gain=3.0,
        max_angular_speed=0.25,
        manipulation_home_orientation_mode="position_only",
    )
    cfg_b = HeadlessRunConfig(
        scenario=scenario,
        position_gain=3.0,
        max_angular_speed=0.25,
        manipulation_home_orientation_mode="position_only",
    )
    cfg_changed_gain = HeadlessRunConfig(
        scenario=scenario,
        position_gain=1.0,
        max_angular_speed=0.25,
        manipulation_home_orientation_mode="position_only",
    )
    cfg_changed_mode = HeadlessRunConfig(
        scenario=scenario,
        position_gain=3.0,
        max_angular_speed=0.25,
        manipulation_home_orientation_mode="target",
    )
    assert compute_run_config_fingerprint(cfg_a) == compute_run_config_fingerprint(cfg_b)
    assert compute_run_config_fingerprint(cfg_a) != compute_run_config_fingerprint(
        cfg_changed_gain
    )
    assert compute_run_config_fingerprint(cfg_a) != compute_run_config_fingerprint(
        cfg_changed_mode
    )


def test_write_json_atomic_and_load_resumable_runs(tmp_path):
    target = tmp_path / "bench.json"
    payload = {
        "runs": [
            {"scenario_id": "s1", "config_fingerprint": "fp1", "success": True},
            {"scenario_id": "s2", "config_fingerprint": "fp2", "success": False},
        ]
    }
    write_json_atomic(target, payload)
    assert target.exists()
    # Nenhum arquivo temporario .tmp deve sobrar no diretorio.
    assert list(tmp_path.glob("*.tmp")) == []

    loaded = load_resumable_runs(target)
    assert set(loaded.keys()) == {("s1", "fp1"), ("s2", "fp2")}
    assert loaded[("s1", "fp1")]["success"] is True
    assert load_resumable_runs(tmp_path / "missing.json") == {}


def _load_benchmark_cli_module():
    script_path = (
        Path(__file__).resolve().parents[4]
        / "scripts"
        / "run_headless_manipulation_benchmark.py"
    )
    spec = importlib.util.spec_from_file_location("run_headless_cli", script_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _fake_headless_result(cfg: HeadlessRunConfig) -> dict:
    fp = compute_run_config_fingerprint(cfg)
    return {
        "scenario_id": cfg.scenario.scenario_id,
        "scenario_index": cfg.scenario.index,
        "category": cfg.scenario.category,
        "config_fingerprint": fp,
        "position_gain": float(cfg.position_gain),
        "manipulation_home_orientation_mode": cfg.manipulation_home_orientation_mode or "target",
        "success": True,
        "controller_approved": True,
        "abort_reason": None,
        "waypoints_reached": 3,
        "total_simulated_time_s": 25.0,
        "wall_time_s": 0.05,
        "control_steps": 100,
        "command_rate_hz": 50.0,
        "waypoints": [],
        "final_errors": {
            "cube_position_error_mm": 0.2,
            "drop_position_error_mm": 0.3,
            "home_position_error_mm": 0.4,
            "last_position_error_mm": 0.4,
            "last_orientation_error_deg": 0.1,
            "last_task_error_norm": 0.0004,
        },
        "cbf": {
            fam: {
                "mode": "enforce",
                "h_min_m": 0.01,
                "d_min_m": 0.02,
                "closest_at_h_min": "pair",
                "h_min_time_s": 1.0,
                "evaluated_steps": 100,
                "active_steps": 0,
                "active_fraction": 0.0,
            }
            for fam in ("self_collision", "workspace", "cylinder", "cube")
        },
        "qp": {
            "solve_count": 100,
            "infeasible_or_error_count": 0,
            "status_counts": {"solved": 100},
            "mean_iterations": 25.0,
            "max_iterations": 50,
            "max_bound_violation": 0.0,
            "max_cbf_violation": 0.0,
        },
        "joint_saturation": {"saturated_fraction": 0.0},
        "orientation_error": {"max_after_cube_deg": 0.1},
    }


def test_benchmark_cli_incremental_atomic_writes_and_resume(tmp_path, monkeypatch):
    cli = _load_benchmark_cli_module()
    out_file = tmp_path / "curated_bench.json"

    executed_ids: list[str] = []
    snapshots_written: list[int] = []
    real_write = cli.write_json_atomic

    def fake_batch(configs, *, max_workers=1, on_scenario_complete=None):
        results = []
        for idx, cfg in enumerate(configs):
            executed_ids.append(cfg.scenario.scenario_id)
            res = _fake_headless_result(cfg)
            results.append(res)
            if on_scenario_complete is not None:
                on_scenario_complete(idx, cfg, res)
        return results

    def spy_write(path, payload):
        snapshots_written.append(len(payload["runs"]))
        return real_write(path, payload)

    monkeypatch.setattr(cli, "run_headless_batch", fake_batch)
    monkeypatch.setattr(cli, "write_json_atomic", spy_write)

    # 1) Primeira execucao (originals com ganho 3.0 -> 3 cenarios): deve gravar apos CADA cenario.
    rc = cli.main(
        [
            "--suite",
            "originals",
            "--original-gains",
            "3.0",
            "--workers",
            "1",
            "--output",
            str(out_file),
        ]
    )
    assert rc == 0
    assert len(executed_ids) == 3
    # Gravacoes incrementais: 1, 2, 3 + consolidacao final (3).
    assert snapshots_written[:3] == [1, 2, 3]
    saved = json.loads(out_file.read_text(encoding="utf-8"))
    assert saved["progress"]["completed"] == 3
    assert saved["progress"]["in_progress"] is False

    # 2) Simula falha parcial mantendo apenas 2 dos 3 cenarios no JSON e retoma com --resume.
    saved["runs"] = saved["runs"][:2]
    real_write(out_file, saved)
    executed_ids.clear()
    snapshots_written.clear()

    rc2 = cli.main(
        [
            "--suite",
            "originals",
            "--original-gains",
            "3.0",
            "--workers",
            "1",
            "--resume",
            "--output",
            str(out_file),
        ]
    )
    assert rc2 == 0
    # Somente o 3o cenario deve ser executado!
    assert executed_ids == ["manipulation_scenario_03_diagonal"]
    resumed_data = json.loads(out_file.read_text(encoding="utf-8"))
    assert resumed_data["progress"]["completed"] == 3
    assert resumed_data["progress"]["resumed"] == 2
    assert resumed_data["progress"]["executed_this_run"] == 1
    assert [r["scenario_id"] for r in resumed_data["runs"]] == [
        "manipulation_scenario_01_base",
        "manipulation_scenario_02_lateral",
        "manipulation_scenario_03_diagonal",
    ]

    # 3) Retomada com tudo concluido e mesma config -> 0 reexecucoes.
    executed_ids.clear()
    rc3 = cli.main(
        [
            "--suite",
            "originals",
            "--original-gains",
            "3.0",
            "--workers",
            "1",
            "--resume",
            "--output",
            str(out_file),
        ]
    )
    assert rc3 == 0
    assert executed_ids == []

    # 4) Alteracao de configuracao (ex.: --home-orientation-mode position_only) invalida cache.
    executed_ids.clear()
    rc4 = cli.main(
        [
            "--suite",
            "originals",
            "--original-gains",
            "3.0",
            "--home-orientation-mode",
            "position_only",
            "--workers",
            "1",
            "--resume",
            "--output",
            str(out_file),
        ]
    )
    assert rc4 == 0
    assert len(executed_ids) == 3


def test_extreme_03_uaibot_starts_feasible_and_serializes_strict_json(tmp_path):
    pytest.importorskip("uaibot")
    from ur_cbf_control.scenario_matrix import build_extreme_cbf_scenarios

    ext3 = build_extreme_cbf_scenarios()[2]
    result = run_headless_scenario(
        HeadlessRunConfig(
            scenario=ext3.scenario,
            position_gain=3.0,
            max_angular_speed=0.25,
            manipulation_home_orientation_mode="position_only",
            orientation_error_mode="log",
            qp_time_limit=1.0,
            max_control_duration=0.4,
        )
    )
    assert result["distance_backend"]["global"] == "uaibot"
    assert result["qp"]["infeasible_or_error_count"] == 0
    assert result["control_steps"] == 20
    assert result["cbf"]["cylinder"]["h_min_m"] > 0.0
    assert result["cube_verification"]["passed"] is False
    out = write_json_atomic(tmp_path / "ext3.json", result)
    assert out.exists()


def test_benchmark_cli_rejects_removed_analytic_backend():
    cli = _load_benchmark_cli_module()
    with pytest.raises(SystemExit) as exc:
        cli.main(["--suite", "originals", "--distance-backend", "analytic"])
    assert "removido" in str(exc.value).lower()
    with pytest.raises(SystemExit) as exc2:
        cli.main(["--suite", "originals", "--cylinder-distance-backend", "analytic"])
    assert "removido" in str(exc2.value).lower()


def test_config_fingerprint_changes_with_require_cube_verification():
    scenario = build_original_scenarios()[0]
    cfg_off = HeadlessRunConfig(scenario=scenario, require_cube_verification=False)
    cfg_on = HeadlessRunConfig(scenario=scenario, require_cube_verification=True)
    assert compute_run_config_fingerprint(cfg_off) != compute_run_config_fingerprint(
        cfg_on
    )


def test_benchmark_cli_curated_ids_and_require_cube_verification(tmp_path, monkeypatch):
    cli = _load_benchmark_cli_module()
    out_file = tmp_path / "subset.json"
    seen: list[tuple[str, bool | None]] = []

    def fake_batch(configs, *, max_workers=1, on_scenario_complete=None):
        results = []
        for idx, cfg in enumerate(configs):
            seen.append((cfg.scenario.scenario_id, cfg.require_cube_verification))
            res = _fake_headless_result(cfg)
            res["cube_verification"] = {
                "passed": cfg.scenario.category != "extreme_cbf",
                "summary_reason": "ok",
                "criteria": {},
            }
            if cfg.scenario.category == "extreme_cbf":
                res["success"] = False
            results.append(res)
            if on_scenario_complete is not None:
                on_scenario_complete(idx, cfg, res)
        return results

    monkeypatch.setattr(cli, "run_headless_batch", fake_batch)
    rc = cli.main(
        [
            "--suite",
            "curated",
            "--curated-ids",
            "robust_01_front_base",
            "extreme_01_workspace_boundary_blocked",
            "--require-cube-verification",
            "--workers",
            "1",
            "--output",
            str(out_file),
        ]
    )
    assert rc == 0
    assert seen == [
        ("robust_01_front_base", True),
        ("extreme_01_workspace_boundary_blocked", True),
    ]
    data = json.loads(out_file.read_text(encoding="utf-8"))
    assert len(data["runs"]) == 2
    assert data["summary"]["robust_validated"]["cube_verification_pass_count"] == 1
    assert data["summary"]["extreme_cbf"]["cube_verification_pass_count"] == 0
