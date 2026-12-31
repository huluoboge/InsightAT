#!/usr/bin/env python3
"""Generate final third-batch JSON/Markdown from preserved run evidence."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


ROOT = Path(
    "/run/user/1000/cursor_agent_stores/"
    "bc-15321764-1267-47d4-b5f9-05db552b423c/files/internal/"
    "third-batch/recon"
)
OUTPUT_ROOT = Path(
    "/home/recon/data/eth3d-prj/feature-pinhole-89fb31ef-third-batch"
)
TARGET_COMMIT = "89fb31ef03fc309cff9bab7780ae42b0fcde09d8"


def load(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def f(value: Any, digits: int = 3) -> str:
    if not isinstance(value, (int, float)):
        return "—"
    return f"{value:.{digits}f}"


def main() -> int:
    input_manifest = load(ROOT / "input-manifest.json")
    statuses = load(ROOT / "run-status.json")
    rows: list[dict[str, Any]] = []
    for status in statuses:
        run_dir = ROOT / "runs" / f"{status['scene']}-{status['run_id']}"
        resources = load(run_dir / f"resource-summary-{status['scene']}.json")
        artifacts = run_dir / "artifacts"
        run = load(artifacts / "run.json") if (artifacts / "run.json").is_file() else {}
        evaluation_path = run_dir / "evaluation" / "pose_evaluation.json"
        evaluation = load(evaluation_path) if evaluation_path.is_file() else {}
        scene_eval = next(
            (
                item
                for item in evaluation.get("scenes", [])
                if item.get("scene") == status["scene"]
            ),
            {},
        )
        timing_path = artifacts / "sfm_timing.json"
        timing = load(timing_path) if timing_path.is_file() else {}
        poses_path = artifacts / "poses.json"
        poses = load(poses_path) if poses_path.is_file() else {}
        common_names = set(poses.get("matching", {}).get("common_image_names", []))
        missing_names = sorted(
            {
                item.get("image_name")
                for item in poses.get("ground_truth", [])
                if item.get("image_name")
            }
            - common_names
        )
        rows.append(
            {
                **status,
                "started_at_local": resources.get("started_at_local"),
                "finished_at_local": resources.get("finished_at_local"),
                "wall_seconds": run.get("elapsed_wall_s"),
                "stage_total_seconds": timing.get("total_s"),
                "stage_times": timing.get("steps", []),
                "unregistered_image_names": missing_names,
                "position_rmse_m_external_reference": scene_eval.get("position_rmse_m"),
                "rotation_rmse_deg_external_reference": scene_eval.get("rotation_rmse_deg"),
                "max_process_tree_rss_bytes": resources.get("max_process_tree_rss_bytes"),
                "min_mem_available_bytes": resources.get("min_mem_available_bytes"),
                "min_home_free_bytes": resources.get("min_home_free_bytes"),
                "min_tmp_free_bytes": resources.get("min_tmp_free_bytes"),
                "resource_stop_reason": resources.get("stop_reason"),
                "evidence_directory": str(run_dir),
                "sfm_output_directory": str(
                    OUTPUT_ROOT / f"{status['scene']}-{status['run_id']}"
                ),
            }
        )

    scene_summary: dict[str, dict[str, Any]] = {}
    for row in rows:
        scene_summary.setdefault(row["scene"], {"runs": []})["runs"].append(row)
    for scene, summary in scene_summary.items():
        successful = [item for item in summary["runs"] if item["complete"]]
        summary["run_count"] = len(summary["runs"])
        summary["successful_run_count"] = len(successful)
        summary["registration_counts"] = [
            f"{item['registered']}/{item['expected']}" for item in summary["runs"]
        ]
        summary["position_rmse_m_external_reference"] = [
            item["position_rmse_m_external_reference"] for item in summary["runs"]
        ]
        summary["rotation_rmse_deg_external_reference"] = [
            item["rotation_rmse_deg_external_reference"] for item in summary["runs"]
        ]

    resource_fields = {
        "max_process_tree_rss_bytes": max,
        "min_mem_available_bytes": min,
        "min_home_free_bytes": min,
        "min_tmp_free_bytes": min,
    }
    aggregate_resources: dict[str, Any] = {}
    for field, reducer in resource_fields.items():
        present = [row[field] for row in rows if isinstance(row[field], (int, float))]
        if present:
            target_value = reducer(present)
            target_row = next(row for row in rows if row[field] == target_value)
            aggregate_resources[field] = {
                "value_bytes": target_value,
                "value_gib": target_value / 1024**3,
                "run": f"{target_row['scene']}-{target_row['run_id']}",
            }
    aggregate_resources["resource_guard_stops"] = [
        f"{row['scene']}-{row['run_id']}"
        for row in rows
        if row.get("resource_stop_reason")
    ]

    result = {
        "schema": "insightat_eth3d_third_batch_results_v1",
        "target_branch": "feature/pinhole",
        "target_commit": TARGET_COMMIT,
        "source_data_root": input_manifest["dataset_root"],
        "input_manifest_sha256": __import__("hashlib").sha256(
            (ROOT / "input-manifest.json").read_bytes()
        ).hexdigest(),
        "scene_count_available": len(input_manifest["scenes"]),
        "image_count_available": sum(
            scene["image_count_verified"] for scene in input_manifest["scenes"]
        ),
        "result_run_count": len(rows),
        "successful_run_count": sum(row["complete"] for row in rows),
        "all_runs_complete": all(row["complete"] for row in rows),
        "reused_second_batch_baseline": {
            "scene": "delivery_area",
            "run_id": "r2",
            "target_commit": "c7bca9551874232a951e2cb53ea6622351e4e3fe",
            "registered": "44/44",
            "wall_seconds": 357.5,
            "stage_total_seconds": 357.383,
            "max_process_tree_rss_bytes": 1884798976,
            "position_rmse_m_external_reference": 0.039712,
            "rotation_rmse_deg_external_reference": 0.136961,
            "reused_not_rerun": True,
            "evidence_directory": str(ROOT / "runs" / "delivery_area-r2"),
            "source_evidence": (
                "/tmp/insightat-second-batch/eth3d-expansion/runs/delivery_area-r2/"
            ),
        },
        "gt_note": (
            "ETH3D/WAI scene_meta.json poses are external SfM references, not "
            "independently surveyed camera-pose GT. Reported alignment metrics "
            "are not independent measurement errors."
        ),
        "distortion_control": {
            "performed": False,
            "reason": (
                "No local original distorted ETH3D images and matching calibration "
                "were found under the checked dataset/project roots."
            ),
        },
        "scenes": scene_summary,
        "runs": rows,
        "aggregate_resource_extrema": aggregate_resources,
        "resource_limits": {
            "process_tree_rss_max_bytes": 10 * 1024**3,
            "mem_available_min_bytes": 12 * 1024**3,
            "home_free_min_bytes": 20 * 1024**3,
            "tmp_free_min_bytes": 5 * 1024**3,
            "sampling_interval_seconds": 1,
        },
    }
    (ROOT / "summary.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )

    lines = [
        "# ETH3D 第三批本地场景评测",
        "",
        "- 执行日期：2026-12-29（Asia/Shanghai）",
        f"- 代码：`feature/pinhole`，`{TARGET_COMMIT}`",
        f"- 场景数：本机 13 个 WAI 场景；本批新测 11 个场景，另给 `delivery_area` 增加两次重复。",
        f"- 本批运行：{len(rows)} 次；完整且有效：{sum(row['complete'] for row in rows)} 次。",
        f"- 输入：{result['image_count_available']} 张图；逐图路径、SHA-256、尺寸、字节与场景 GT 数见 `input-manifest.json`。",
        "- 不含：原始影像和特征缓存；归档的是命令、日志、位姿/图像索引、阶段时间、评估与资源采样。",
        "",
        "## 结果",
        "",
        "| 场景/run | 注册 | 墙钟 s | 流水线 s | 峰值 RSS GiB | 位置 RMSE m* | 旋转 RMSE °* | 判定 / 重试原因 |",
        "|---|---:|---:|---:|---:|---:|---:|---|",
        "| `delivery_area-r2` | 44/44 | 357.500 | 357.383 | 1.755 | 0.039712 | 0.136961 | 第二批基线（SHA `c7bca9551874232a951e2cb53ea6622351e4e3fe`）；原始证据随本目录归档，未重跑 |",
    ]
    for row in rows:
        lines.append(
            "| "
            + f"`{row['scene']}-{row['run_id']}` | "
            + f"{row['registered']}/{row['expected']} | "
            + f"{f(row['wall_seconds'])} | "
            + f"{f(row['stage_total_seconds'])} | "
            + f"{f((row['max_process_tree_rss_bytes'] or 0) / 1024**3)} | "
            + f"{f(row['position_rmse_m_external_reference'], 6)} | "
            + f"{f(row['rotation_rmse_deg_external_reference'], 6)} | "
            + (
                "完整"
                if row["complete"]
                else "; ".join(row["issues"])
                + (
                    "；未注册: " + ", ".join(row["unregistered_image_names"])
                    if row["unregistered_image_names"]
                    else ""
                )
            )
            + " |"
        )
    lines += [
        "",
        "\\* 以上精度为与 WAI 外部 SfM 参考位姿的 Sim(3) 对齐误差，不是独立测量相机位姿 GT 误差。",
        "",
        "## 口径与方法",
        "",
        "- 所有当前结果均基于 `feature/pinhole` 目标 SHA；2026-10 的 13/13 旧跑使用非目标代码，不计本批。",
        "- `delivery_area-r2` 是先前 `c7bca9551874232a951e2cb53ea6622351e4e3fe` 上的成功基线；当前 HEAD `89fb31ef03fc309cff9bab7780ae42b0fcde09d8` 与该基线之间仅有文档路径变化，产品源码与四个已核对 CLI 二进制哈希相同。该历史运行被复用作比较，不算成本批新运行。",
        "- 评测配置沿用上一轮：独立输出目录，`isat_sfm -i <scene>/images -w <scene>/work --undistort --binary`，默认策略/默认内参细化行为，不传外部位姿或 GT。",
        "- 场景初次不完整、退出非零、稀疏模型/去畸变输出不完整、位姿注册不足、外部参考评估无效，或位置 RMSE >1 m / 旋转 RMSE >10° 时，按计划追加两次重跑。阈值只用作明显异常的触发条件，不代表精度接受标准。",
        "- `delivery_area-r3` 和 `delivery_area-r4` 是在第二批成功的 `delivery_area-r2` 之外追加的两次重复；只有追加运行异常时再做额外恢复重跑。",
        "- RSS、`MemAvailable`、`/home` 和 `/tmp` 每秒采样；达到 10 GiB 进程树 RSS，或可用内存/磁盘空间低于 12 GiB / 20 GiB / 5 GiB 时，守护器终止当前进程组。",
        "- 17 次当前批次运行的实测极值：峰值进程树 RSS "
        + f"{f(aggregate_resources['max_process_tree_rss_bytes']['value_gib'], 2)} GiB "
        + f"（{aggregate_resources['max_process_tree_rss_bytes']['run']}）；"
        + f"最低 MemAvailable {f(aggregate_resources['min_mem_available_bytes']['value_gib'], 2)} GiB "
        + f"（{aggregate_resources['min_mem_available_bytes']['run']}）；"
        + f"最低 `/home` 可用 {f(aggregate_resources['min_home_free_bytes']['value_gib'], 2)} GiB "
        + f"（{aggregate_resources['min_home_free_bytes']['run']}）；"
        + f"最低 `/tmp` 可用 {f(aggregate_resources['min_tmp_free_bytes']['value_gib'], 2)} GiB "
        + f"（{aggregate_resources['min_tmp_free_bytes']['run']}）。"
        + (
            " 没有触发资源保护停止。"
            if not aggregate_resources["resource_guard_stops"]
            else " 触发保护停止：" + ", ".join(aggregate_resources["resource_guard_stops"]) + "。"
        ),
        "- `scene_meta.json` 中的 WAI pose 是另一个 SfM 的输出，并非独立测量 GT；误差列不得称为独立精度。",
        "",
        "## 构建和原始影像对照",
        "",
        f"- 环境与二进制哈希见 `build-and-host-info.txt`；目标 SHA 相对第二批 SHA `c7bca9551874232a951e2cb53ea6622351e4e3fe` 的 `src/` 无差异，增量构建退出码 0。",
        "- `distortion-input-audit.md` 记录了有限范围的数据检查：没有找到本地原始畸变图与匹配标定，因此未做 default/known-intrinsics 畸变对照；WAI PINHOLE 图未冒充原始畸变图。",
        "",
        "## 一手证据目录",
        "",
        "- `build-check.log`、`build-and-host-info.txt`、`revision-context.txt`：当前代码、构建环境、版本差异和工作区状态。",
        "- `input-manifest.json`：13 个本地场景全部逐图输入哈希及 GT/元数据清单。",
        "- `run-plan.json`、`orchestrator.log`、`run-status.json`：运行顺序、完整命令、状态和重试决策。",
        "- `runs/<scene>-<run>/`：完整命令、SfM 日志、阶段 timing、位姿/图像索引、外部参考评估、RSS/内存/磁盘轨迹和资源摘要。",
        "- 主 SfM 输出只保留在 `/home/recon/data/eth3d-prj/feature-pinhole-89fb31ef-third-batch/`，不会复制原图或特征缓存。",
        "",
        "以上完整汇总结构化副本为 `summary.json`；本目录 `SHA256SUMS` 覆盖归档文件（不含其自身）。",
    ]
    (ROOT / "README.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(
        f"Wrote summary for {len(rows)} runs; all_complete={result['all_runs_complete']}"
    )
    return 0 if result["all_runs_complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
