#!/usr/bin/env python3
"""Gera as figuras temporais padrao IEEE (PDF vetorial + PNG 300 DPI) da dissertacao.

Le os CSVs e JSONs produzidos por ``scripts/run_headless_manipulation_benchmark.py``
com ``--record-timeseries`` e gera quatro figuras em ``docs/figuras_dissertacao/``:
  1) fig_01_robust01_cbf_barriers.(pdf|png)  - h(t) das 4 CBFs no robust_01 (Analitico vs UAIbot GAP)
  2) fig_02_robust01_erro_e_qdot.(pdf|png)   - erro de posicao e ||qdot|| no robust_01
  3) fig_03_robust01_elevacao_e_garra.(pdf|png) - elevacao na saida da mesa, z_TCP/z_cubo e abertura RG2
  4) fig_04_extremos_cbf_comparacao.(pdf|png)   - h(t) e ||qdot|| nos extremos 01, 02 e 03 (destaque extreme_03)
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.axes_grid1.inset_locator import inset_axes
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_RESULTS_DIR = REPO_ROOT / "results"
DEFAULT_OUTPUT_DIR = REPO_ROOT / "docs" / "figuras_dissertacao"

# Paleta IEEE / Okabe-Ito acessivel a daltonismo.
COLOR_ANALYTIC = "#0072B2"
COLOR_UAIBOT = "#D55E00"
COLOR_SECONDARY = "#009E73"
COLOR_INFEASIBLE = "#C00000"
COLOR_ZERO = "#4D4D4D"
COLOR_WP = "#7A7A7A"


def configure_ieee_style() -> None:
    """Configura tipografia e proporcoes legiveis em coluna dupla IEEE (fontes >= 8 pt)."""

    plt.rcParams.update(
        {
            "font.family": "serif",
            "font.serif": ["DejaVu Serif", "Times New Roman", "Times"],
            "mathtext.fontset": "dejavuserif",
            "font.size": 8.5,
            "axes.titlesize": 9.0,
            "axes.labelsize": 8.5,
            "xtick.labelsize": 8.0,
            "ytick.labelsize": 8.0,
            "legend.fontsize": 8.0,
            "axes.linewidth": 0.75,
            "grid.linewidth": 0.5,
            "grid.alpha": 0.35,
            "lines.linewidth": 1.35,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
            "savefig.dpi": 300,
        }
    )


def _float_or_nan(raw: str) -> float:
    return float(raw) if raw not in ("", None) else float("nan")


def load_timeseries_csv(path: Path) -> dict[str, np.ndarray | list[str]]:
    if not path.exists():
        raise FileNotFoundError(f"Serie temporal nao encontrada: {path}")
    cols: dict[str, list[Any]] = {
        "t_s": [],
        "waypoint_index": [],
        "phase": [],
        "pos_error_mm": [],
        "ori_error_deg": [],
        "tcp_z_mm": [],
        "cube_z_mm": [],
        "cube_elevation_mm": [],
        "gripper_width_mm": [],
        "h_self_mm": [],
        "h_workspace_mm": [],
        "h_cylinder_mm": [],
        "h_cube_mm": [],
        "qdot_norm": [],
        "qp_status": [],
    }
    with path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            cols["t_s"].append(_float_or_nan(row["t_s"]))
            cols["waypoint_index"].append(int(row["waypoint_index"]))
            cols["phase"].append(row["phase"])
            cols["pos_error_mm"].append(_float_or_nan(row["pos_error_mm"]))
            cols["ori_error_deg"].append(_float_or_nan(row["ori_error_deg"]))
            cols["tcp_z_mm"].append(_float_or_nan(row["tcp_z_mm"]))
            cols["cube_z_mm"].append(_float_or_nan(row["cube_z_mm"]))
            cols["cube_elevation_mm"].append(_float_or_nan(row["cube_elevation_mm"]))
            cols["gripper_width_mm"].append(_float_or_nan(row["gripper_width_mm"]))
            cols["h_self_mm"].append(_float_or_nan(row["h_self_mm"]))
            cols["h_workspace_mm"].append(_float_or_nan(row["h_workspace_mm"]))
            cols["h_cylinder_mm"].append(_float_or_nan(row["h_cylinder_mm"]))
            cols["h_cube_mm"].append(_float_or_nan(row["h_cube_mm"]))
            cols["qdot_norm"].append(_float_or_nan(row["qdot_norm"]))
            cols["qp_status"].append(row["qp_status"])

    out: dict[str, np.ndarray | list[str]] = {}
    for key, values in cols.items():
        if key in ("phase", "qp_status"):
            out[key] = values
        elif key == "waypoint_index":
            out[key] = np.asarray(values, dtype=int)
        else:
            out[key] = np.asarray(values, dtype=float)
    return out


def _waypoint_transitions(ts: dict[str, Any]) -> list[tuple[float, str]]:
    """Retorna os instantes de troca de waypoint (WP0->WP1 e WP1->WP2)."""

    wp = ts["waypoint_index"]
    t = ts["t_s"]
    transitions: list[tuple[float, str]] = []
    for idx in range(1, len(wp)):
        if wp[idx] != wp[idx - 1]:
            label = "Pega (WP0→1)" if wp[idx] == 1 else "Soltura (WP1→2)"
            transitions.append((float(t[idx]), label))
    return transitions


def _save_figure(fig: plt.Figure, output_dir: Path, stem: str) -> tuple[Path, Path]:
    output_dir.mkdir(parents=True, exist_ok=True)
    pdf_path = output_dir / f"{stem}.pdf"
    png_path = output_dir / f"{stem}.png"
    fig.savefig(pdf_path, bbox_inches="tight", pad_inches=0.04)
    fig.savefig(png_path, dpi=300, bbox_inches="tight", pad_inches=0.04)
    plt.close(fig)
    return pdf_path, png_path


def plot_fig01_robust01_cbfs(
    ana: dict[str, Any],
    uai: dict[str, Any],
    output_dir: Path,
) -> tuple[Path, Path]:
    fig, axes = plt.subplots(2, 2, figsize=(7.16, 4.7), sharex=True)
    panels = [
        ("h_self_mm", "(a) Autocolisão $h_{\\mathrm{self}}(t)$"),
        ("h_workspace_mm", "(b) Fronteira do workspace $h_{\\mathrm{ws}}(t)$"),
        ("h_cylinder_mm", "(c) Mesa cilíndrica $h_{\\mathrm{cyl}}(t)$"),
        ("h_cube_mm", "(d) Cubo $h_{\\mathrm{cube}}(t)$"),
    ]
    transitions = _waypoint_transitions(uai)

    for ax, (col, title) in zip(axes.flat, panels):
        ax.axhline(0.0, color=COLOR_ZERO, linestyle=":", linewidth=0.9, zorder=1)
        ax.plot(
            ana["t_s"],
            ana[col],
            color=COLOR_ANALYTIC,
            linestyle="--",
            linewidth=1.35,
            label="Analítico (esfera envolvente)",
        )
        ax.plot(
            uai["t_s"],
            uai[col],
            color=COLOR_UAIBOT,
            linestyle="-",
            linewidth=1.45,
            label="UAIbot GAP ($h=1$ mm, $\\varepsilon=0{,}5$ mm)",
        )
        for t_tr, _ in transitions:
            ax.axvline(t_tr, color=COLOR_WP, linestyle=":", linewidth=0.8, alpha=0.8)
        ax.set_title(title, pad=4)
        ax.set_ylabel("$h$ (mm)")
        ax.grid(True)

    # Anotacoes de transicao no painel (a), na faixa inferior livre (sem sobreposicao)
    ax0 = axes[0, 0]
    ax0.set_ylim(-0.6, 13.6)
    for t_tr, short_lbl in ((transitions[0][0], "WP0→1\n(pega)"), (transitions[1][0], "WP1→2\n(soltura)")):
        ha_align = "right" if "WP0" in short_lbl else "left"
        dx = -0.45 if "WP0" in short_lbl else 0.45
        ax0.text(
            t_tr + dx,
            2.1,
            short_lbl,
            fontsize=7.8,
            color="#444444",
            va="bottom",
            ha=ha_align,
        )

    # Zoom na recuperacao pos-pega em h_cylinder (painel c)
    ax_cyl = axes[1, 0]
    ax_cyl.set_ylim(-24.0, 208.0)
    ax_ins = inset_axes(
        ax_cyl,
        width="48%",
        height="48%",
        loc="upper right",
        borderpad=0.9,
    )
    ax_ins.axhline(0.0, color=COLOR_ZERO, linestyle=":", linewidth=0.8)
    ax_ins.plot(ana["t_s"], ana["h_cylinder_mm"], color=COLOR_ANALYTIC, ls="--", lw=1.25)
    ax_ins.plot(uai["t_s"], uai["h_cylinder_mm"], color=COLOR_UAIBOT, ls="-", lw=1.35)
    ax_ins.set_xlim(17.2, 19.6)
    ax_ins.set_ylim(-16.5, 9.5)
    ax_ins.grid(True, alpha=0.3)
    ax_ins.tick_params(labelsize=7.5)
    ax_ins.text(
        0.96,
        0.92,
        "Zoom pós-pega",
        transform=ax_ins.transAxes,
        fontsize=7.6,
        ha="right",
        va="top",
        color="#333333",
    )
    ax_ins.annotate(
        "-13,65 mm",
        xy=(17.60, -13.65),
        xytext=(18.18, -14.8),
        fontsize=7.5,
        color=COLOR_ANALYTIC,
        arrowprops={"arrowstyle": "->", "color": COLOR_ANALYTIC, "lw": 0.75},
    )
    ax_ins.annotate(
        "-7,20 mm",
        xy=(17.60, -7.20),
        xytext=(18.22, -7.8),
        fontsize=7.5,
        color=COLOR_UAIBOT,
        arrowprops={"arrowstyle": "->", "color": COLOR_UAIBOT, "lw": 0.75},
    )

    axes[1, 0].set_xlabel("Tempo simulado $t$ (s)")
    axes[1, 1].set_xlabel("Tempo simulado $t$ (s)")
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(
        handles,
        labels,
        loc="upper center",
        ncol=2,
        frameon=True,
        bbox_to_anchor=(0.5, 0.995),
    )
    fig.subplots_adjust(left=0.09, right=0.985, top=0.87, bottom=0.10, hspace=0.22, wspace=0.24)
    return _save_figure(fig, output_dir, "fig_01_robust01_cbf_barriers")


def plot_fig02_robust01_error_and_qdot(
    ana: dict[str, Any],
    uai: dict[str, Any],
    output_dir: Path,
) -> tuple[Path, Path]:
    fig, (ax_err, ax_qd) = plt.subplots(2, 1, figsize=(7.16, 4.1), sharex=True)
    transitions = _waypoint_transitions(uai)

    ax_err.plot(
        ana["t_s"],
        np.maximum(ana["pos_error_mm"], 1e-2),
        color=COLOR_ANALYTIC,
        ls="--",
        lw=1.35,
        label=f"Analítico ($T={ana['t_s'][-1]:.2f}$ s)".replace(".", ","),
    )
    ax_err.plot(
        uai["t_s"],
        np.maximum(uai["pos_error_mm"], 1e-2),
        color=COLOR_UAIBOT,
        ls="-",
        lw=1.45,
        label=f"UAIbot GAP ($T={uai['t_s'][-1]:.2f}$ s)".replace(".", ","),
    )
    ax_err.axhline(
        2.0,
        color=COLOR_SECONDARY,
        ls=":",
        lw=0.95,
        label="Tol. intermediária (2 mm)",
    )
    ax_err.axhline(
        1.0,
        color=COLOR_ZERO,
        ls="-.",
        lw=0.9,
        label="Tol. final HOME (1 mm)",
    )
    ax_err.set_yscale("log")
    ax_err.set_ylim(0.006, 2600.0)
    ax_err.set_ylabel("Erro de posição $\\|e_p\\|$ (mm)")
    ax_err.set_title("(a) Convergência cartesiana por waypoint (robust_01_front_base)", pad=4)
    ax_err.grid(True, which="both", alpha=0.3)

    ax_qd.plot(
        ana["t_s"],
        ana["qdot_norm"],
        color=COLOR_ANALYTIC,
        ls="--",
        lw=1.35,
        label="Analítico",
    )
    ax_qd.plot(
        uai["t_s"],
        uai["qdot_norm"],
        color=COLOR_UAIBOT,
        ls="-",
        lw=1.45,
        label="UAIbot GAP",
    )
    ax_qd.set_ylabel("$\\|\\dot{q}\\|_2$ (rad/s)")
    ax_qd.set_xlabel("Tempo simulado $t$ (s)")
    ax_qd.set_title("(b) Norma da velocidade articular comandada pelo QP", pad=4)
    ax_qd.set_ylim(-0.03, max(float(np.nanmax(ana["qdot_norm"])), float(np.nanmax(uai["qdot_norm"]))) * 1.15)
    ax_qd.grid(True)

    for ax in (ax_err, ax_qd):
        for t_tr, _ in transitions:
            ax.axvline(t_tr, color=COLOR_WP, ls=":", lw=0.85, alpha=0.85)
    for t_tr, lbl in transitions:
        ax_err.text(t_tr + 0.3, 1800.0, lbl, fontsize=8.0, color="#444444", va="top")

    ax_err.legend(loc="lower left", ncol=1, frameon=True, framealpha=0.95)
    fig.tight_layout()
    return _save_figure(fig, output_dir, "fig_02_robust01_erro_e_qdot")


def plot_fig03_robust01_elevation_and_gripper(
    ana: dict[str, Any],
    uai: dict[str, Any],
    output_dir: Path,
) -> tuple[Path, Path]:
    fig, (ax_zoom, ax_full) = plt.subplots(2, 1, figsize=(7.16, 4.3))

    # Painel (a): Zoom na janela de elevacao apos fechamento da RG2 (WP1 inicio)
    mask_a = (ana["t_s"] >= 17.0) & (ana["t_s"] <= 21.0)
    mask_u = (uai["t_s"] >= 17.0) & (uai["t_s"] <= 21.0)
    ax_zoom.axhline(0.0, color=COLOR_ZERO, ls=":", lw=0.9)
    ax_zoom.axhline(
        10.0,
        color=COLOR_SECONDARY,
        ls="-.",
        lw=1.0,
        label="Limiar lifted_from_table (10 mm)",
    )
    ax_zoom.plot(
        ana["t_s"][mask_a],
        ana["cube_elevation_mm"][mask_a],
        color=COLOR_ANALYTIC,
        ls="--",
        lw=1.45,
        label="Analítico (máx. $+13{,}59$ mm)",
    )
    ax_zoom.plot(
        uai["t_s"][mask_u],
        uai["cube_elevation_mm"][mask_u],
        color=COLOR_UAIBOT,
        ls="-",
        lw=1.55,
        label="UAIbot GAP (máx. $+6{,}50$ mm)",
    )
    # Marca picos
    i_peak_a = int(np.nanargmax(ana["cube_elevation_mm"][mask_a]))
    t_pa = float(ana["t_s"][mask_a][i_peak_a])
    z_pa = float(ana["cube_elevation_mm"][mask_a][i_peak_a])
    i_peak_u = int(np.nanargmax(uai["cube_elevation_mm"][mask_u]))
    t_pu = float(uai["t_s"][mask_u][i_peak_u])
    z_pu = float(uai["cube_elevation_mm"][mask_u][i_peak_u])
    ax_zoom.plot([t_pa], [z_pa], marker="o", ms=4.5, color=COLOR_ANALYTIC)
    ax_zoom.plot([t_pu], [z_pu], marker="s", ms=4.5, color=COLOR_UAIBOT)
    ax_zoom.annotate(
        f"$+{z_pa:.2f}$ mm (inflação esfera)".replace(".", ","),
        xy=(t_pa, z_pa),
        xytext=(18.35, 19.0),
        fontsize=8.0,
        color=COLOR_ANALYTIC,
        arrowprops={"arrowstyle": "->", "color": COLOR_ANALYTIC, "lw": 0.8},
    )
    ax_zoom.annotate(
        f"$+{z_pu:.2f}$ mm (geometria exata)".replace(".", ","),
        xy=(t_pu, z_pu),
        xytext=(18.92, -9.5),
        fontsize=8.0,
        color=COLOR_UAIBOT,
        arrowprops={"arrowstyle": "->", "color": COLOR_UAIBOT, "lw": 0.8},
    )
    ax_zoom.set_xlim(17.2, 20.8)
    ax_zoom.set_ylim(-24.0, 24.5)
    ax_zoom.set_xlabel("Tempo simulado $t$ (s)")
    ax_zoom.set_ylabel("Elevação $\\Delta z_{\\mathrm{cubo}}$ (mm)")
    ax_zoom.set_title("(a) Saída da mesa após fechamento da garra RG2 (robust_01)", pad=4)
    ax_zoom.grid(True)
    ax_zoom.legend(loc="lower left", frameon=True, framealpha=0.95)

    # Painel (b): Ciclo completo z_TCP(t), z_cubo(t) e abertura da garra RG2 w(t)
    l1 = ax_full.plot(
        ana["t_s"],
        ana["tcp_z_mm"],
        color=COLOR_ANALYTIC,
        ls="--",
        lw=1.35,
        label="$z_{\\mathrm{TCP}}$ (Analítico)",
    )
    l2 = ax_full.plot(
        uai["t_s"],
        uai["tcp_z_mm"],
        color=COLOR_UAIBOT,
        ls="-",
        lw=1.45,
        label="$z_{\\mathrm{TCP}}$ (UAIbot GAP)",
    )
    l3 = ax_full.plot(
        uai["t_s"],
        uai["cube_z_mm"],
        color="#222222",
        ls=":",
        lw=1.25,
        label="$z_{\\mathrm{cubo}}$ (UAIbot)",
    )
    ax_full.set_xlabel("Tempo simulado $t$ (s)")
    ax_full.set_ylabel("Altura $z$ (mm)")
    ax_full.set_ylim(0.0, 860.0)
    ax_full.grid(True)

    ax_w = ax_full.twinx()
    l4 = ax_w.step(
        uai["t_s"],
        uai["gripper_width_mm"],
        where="post",
        color=COLOR_SECONDARY,
        ls="-.",
        lw=1.25,
        label="Abertura RG2 $w(t)$",
    )
    ax_w.set_ylabel("Abertura RG2 $w$ (mm)", color=COLOR_SECONDARY)
    ax_w.tick_params(axis="y", labelcolor=COLOR_SECONDARY)
    ax_w.set_ylim(20.0, 125.0)
    ax_full.set_title("(b) Perfil vertical ($z_{\\mathrm{TCP}}$, $z_{\\mathrm{cubo}}$) e acionamento da garra RG2", pad=4)

    lines = l1 + l2 + l3 + l4
    ax_full.legend(lines, [ln.get_label() for ln in lines], loc="upper right", ncol=2, frameon=True, framealpha=0.95)
    fig.tight_layout()
    return _save_figure(fig, output_dir, "fig_03_robust01_elevacao_e_garra")


def plot_fig04_extremes(
    ext_ana: dict[str, dict[str, Any]],
    ext_uai: dict[str, dict[str, Any]],
    output_dir: Path,
) -> tuple[Path, Path]:
    fig, axes = plt.subplots(2, 3, figsize=(7.16, 4.7), sharex=True)
    specs = [
        (
            "extreme_01_workspace_boundary_blocked",
            "Extremo 01: Fronteira workspace",
            "h_workspace_mm",
            "$h_{\\mathrm{ws}}(t)$",
            "h_cylinder_mm",
            "$h_{\\mathrm{cyl}}(t)$",
        ),
        (
            "extreme_02_high_table_cylinder_cbf_and_reach",
            "Extremo 02: Mesa alta + alcance",
            "h_cylinder_mm",
            "$h_{\\mathrm{cyl}}(t)$",
            "h_cube_mm",
            "$h_{\\mathrm{cube}}(t)$",
        ),
        (
            "extreme_03_inner_high_table_initial_cbf_infeasible",
            "Extremo 03: Mesa interna ($h=0{,}27$ m)",
            "h_cylinder_mm",
            "$h_{\\mathrm{cyl}}(t)$",
            "h_self_mm",
            "$h_{\\mathrm{self}}(t)$",
        ),
    ]

    for col_idx, (sid, title, col_main, lbl_main, col_aux, lbl_aux) in enumerate(specs):
        ax_h = axes[0, col_idx]
        ax_q = axes[1, col_idx]
        da = ext_ana[sid]
        du = ext_uai[sid]

        ax_h.axhline(0.0, color=COLOR_ZERO, ls=":", lw=0.9, zorder=1)
        ax_q.axhline(0.0, color=COLOR_ZERO, ls=":", lw=0.8, zorder=1)

        if len(da["t_s"]) <= 2:
            # Caso extreme_03 analitico: falha imediata primal infeasible em t=0!
            t0 = float(da["t_s"][0])
            h0 = float(da[col_main][0])
            ax_h.plot(
                [t0],
                [h0],
                marker="X",
                ms=8.5,
                color=COLOR_INFEASIBLE,
                zorder=5,
                linestyle="None",
                label="Analítico: inviável ($t=0$)",
            )
            ax_h.annotate(
                f"Analítico:\n$h_{{\\mathrm{{cyl}}}}={h0:.2f}$ mm\nOSQP inviável ($t=0$)".replace(".", ","),
                xy=(t0, h0),
                xytext=(4.6, -21.5),
                fontsize=7.6,
                color=COLOR_INFEASIBLE,
                bbox={"boxstyle": "round,pad=0.22", "fc": "#FFF3F3", "ec": COLOR_INFEASIBLE, "lw": 0.7},
                arrowprops={"arrowstyle": "->", "color": COLOR_INFEASIBLE, "lw": 0.9},
            )
            ax_q.plot(
                [t0],
                [0.0],
                marker="X",
                ms=8.5,
                color=COLOR_INFEASIBLE,
                zorder=5,
                linestyle="None",
                label="Analítico: $\\dot{q}=0$ ($t=0$)",
            )
            ax_h.plot(
                du["t_s"],
                du[col_main],
                color=COLOR_UAIBOT,
                ls="-",
                lw=1.45,
                label=f"UAIbot {lbl_main}",
            )
            ax_h.plot(
                du["t_s"],
                du[col_aux],
                color=COLOR_SECONDARY,
                ls="-.",
                lw=1.25,
                label=f"UAIbot {lbl_aux}",
            )
            ax_h.set_ylim(-26.5, 56.0)
            ax_q.plot(
                du["t_s"],
                du["qdot_norm"],
                color=COLOR_UAIBOT,
                ls="-",
                lw=1.4,
                label="UAIbot GAP (equilíbrio)",
            )
            ax_q.annotate(
                "Equilíbrio seguro\n(0 erros QP)",
                xy=(14.0, float(du["qdot_norm"][min(700, len(du["qdot_norm"]) - 1)])),
                xytext=(10.5, 0.36),
                fontsize=7.6,
                color=COLOR_UAIBOT,
                arrowprops={"arrowstyle": "->", "color": COLOR_UAIBOT, "lw": 0.8},
            )
        else:
            ax_h.plot(
                da["t_s"],
                da[col_main],
                color=COLOR_ANALYTIC,
                ls="--",
                lw=1.35,
                label=f"Analítico {lbl_main}",
            )
            ax_h.plot(
                du["t_s"],
                du[col_main],
                color=COLOR_UAIBOT,
                ls="-",
                lw=1.45,
                label=f"UAIbot {lbl_main}",
            )
            ax_q.plot(
                da["t_s"],
                da["qdot_norm"],
                color=COLOR_ANALYTIC,
                ls="--",
                lw=1.3,
                label="Analítico",
            )
            ax_q.plot(
                du["t_s"],
                du["qdot_norm"],
                color=COLOR_UAIBOT,
                ls="-",
                lw=1.4,
                label="UAIbot GAP",
            )

        ax_h.set_title(title, pad=4, fontsize=8.5)
        ax_h.grid(True)
        ax_h.legend(loc="upper right", fontsize=7.5, frameon=True)
        ax_q.set_xlabel("Tempo $t$ (s)")
        ax_q.set_xlim(-0.8, 25.5)
        ax_q.grid(True)
        if col_idx == 2:
            ax_q.legend(loc="upper right", fontsize=7.5, frameon=True)

    axes[0, 0].set_ylabel("Barreira crítica $h$ (mm)")
    axes[1, 0].set_ylabel("$\\|\\dot{q}\\|_2$ (rad/s)")
    fig.tight_layout()
    return _save_figure(fig, output_dir, "fig_04_extremos_cbf_comparacao")


def generate_all(results_dir: Path, output_dir: Path) -> dict[str, list[str]]:
    configure_ieee_style()
    r1_ana = load_timeseries_csv(
        results_dir / "dissertacao_robust01_analytic_timeseries" / "robust_01_front_base.csv"
    )
    r1_uai = load_timeseries_csv(
        results_dir / "dissertacao_robust01_uaibot_gap_timeseries" / "robust_01_front_base.csv"
    )
    extreme_ids = (
        "extreme_01_workspace_boundary_blocked",
        "extreme_02_high_table_cylinder_cbf_and_reach",
        "extreme_03_inner_high_table_initial_cbf_infeasible",
    )
    ext_ana = {
        sid: load_timeseries_csv(
            results_dir / "dissertacao_extremos_analytic_timeseries" / f"{sid}.csv"
        )
        for sid in extreme_ids
    }
    ext_uai = {
        sid: load_timeseries_csv(
            results_dir / "dissertacao_extremos_uaibot_gap_timeseries" / f"{sid}.csv"
        )
        for sid in extreme_ids
    }

    generated: dict[str, list[str]] = {}
    for name, paths in (
        ("fig_01", plot_fig01_robust01_cbfs(r1_ana, r1_uai, output_dir)),
        ("fig_02", plot_fig02_robust01_error_and_qdot(r1_ana, r1_uai, output_dir)),
        ("fig_03", plot_fig03_robust01_elevation_and_gripper(r1_ana, r1_uai, output_dir)),
        ("fig_04", plot_fig04_extremes(ext_ana, ext_uai, output_dir)),
    ):
        generated[name] = [str(p) for p in paths]
    return generated


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Gera figuras vetoriais IEEE (PDF + PNG) a partir das series temporais."
    )
    parser.add_argument("--results-dir", type=Path, default=DEFAULT_RESULTS_DIR)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    args = parser.parse_args()
    generated = generate_all(args.results_dir, args.output_dir)
    print(json.dumps(generated, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
