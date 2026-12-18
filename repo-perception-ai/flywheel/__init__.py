"""Offline Data Flywheel package: Parquet ZSTD builder, LeRobotDataset v3.0 converter & evaluators."""
from flywheel.dataset_builder import assign_deterministic_split, build_flywheel_dataset
from flywheel.lerobot_converter import (
    decode_video_frames,
    dequantize_depth_log12,
    export_lerobot_v3_dataset,
    quantize_depth_log12,
)
from flywheel.model_evaluator import (
    compute_model_manifest_sha256,
    evaluate_candidate_model,
    evaluate_digital_twin_policy_gate,
    evaluate_lerobot_dataset_gate,
    generate_synthetic_fillet_holdout,
    validate_params_bounds,
)

__all__ = [
    "assign_deterministic_split",
    "build_flywheel_dataset",
    "compute_model_manifest_sha256",
    "decode_video_frames",
    "dequantize_depth_log12",
    "evaluate_candidate_model",
    "evaluate_digital_twin_policy_gate",
    "evaluate_lerobot_dataset_gate",
    "export_lerobot_v3_dataset",
    "generate_synthetic_fillet_holdout",
    "quantize_depth_log12",
    "validate_params_bounds",
]
