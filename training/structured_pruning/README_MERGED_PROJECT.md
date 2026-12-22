# Unified FPGA UAV project — structured pruning provenance

Canonical root: `C:\FPGA\Projects\UAV_CNN_RETRAIN_V2`

The contents of the original UAV_CNN_PRIMER25K tree were COPIED into the
corresponding paths of this canonical root. The original source is retained
until verification and any path adjustments have been completed.
Historical STEP62 diagnostic archives are copied under
`research_history/step62_diagnostics_archive/` if that sibling archive exists.

## Key evidence / source files

- `training/scripts/34_profile_and_structural_prune_float_v1.py`: structural pruning
- `training/scripts/35_finetune_structured_pruned_v1.py`: fine-tuning after pruning
- `training/runs/milestone_C_pruned_raw_candidates_34/`: raw candidates
- `training/runs/milestone_C_finetune_moderate_20261019_230619/`: moderate checkpoint
- `reports/milestone_C_structural_profile_34/profile_C34.json`: channel and MAC profile
- `training/scripts/36_calibrate_moderate_int8_q24_v1.py`: INT8 calibration
- `training/scripts/41_verify_moderate_full_rtl_vs_int8_v1.py`: bit-exact verification
- `reports/milestone_D_moderate_full_bitexact_41/`: bit-exact reports
- `reports/milestone_D_gowin_mac2cycle_47/`: FPGA Gowin reports
- `training/new_experiments/`: later retraining (Step4/Step14 etc.)
- `STEP62_CAMERA_AEC60_V1/`: current, protected working FPGA project

## Critical caveats

1. Migration does not alter the running STEP62 project or Gowin paths.
2. Preexisting different files were preserved; old variants are under
   `research_history/primer25k_conflicts/` (see migration journal).
3. Some legacy text files still contain absolute references to the old
   `UAV_CNN_PRIMER25K` root. They may need manual path repair BEFORE rerunning
   historical scripts; do not change working STEP62 configuration.
4. Do NOT delete the original old project until verification succeeds
   and all needed legacy scripts have been validated under this root.
5. All calculations/metrics refer to their respective checkpoint versions.

## Migration accounting

- copied: 12967
- Protected STEP62 RTL/ROM/bitstream/config fingerprinted: 63 files
- Found old absolute path mentions (sampled text files): 130 files
- Journal: `docs/project_merge/MERGE_JOURNAL_20261110_230848_8be02d.jsonl`

## Example of legacy references requiring review

- `checkpoints/CHECKPOINT_BOARD_TOP_GOWIN_STAGE_V3/stage_manifest_v3.json`
- `checkpoints/CHECKPOINT_BOARD_TOP_GOWIN_STAGE_V3/CAM85_C47_BOARD_STAGE_V3/impl/gwsynthesis/CAM85_C47_BOARD_STAGE_V3.prj`
- `checkpoints/CHECKPOINT_BOARD_TOP_GOWIN_STAGE_V3/CAM85_C47_BOARD_STAGE_V3/impl/pnr/CAM85_C47_BOARD_STAGE_V3.rpt.txt`
- `checkpoints/CHECKPOINT_BOARD_TOP_GOWIN_STAGE_V3/CAM85_C47_BOARD_STAGE_V3/impl/temp/rtl_parser_arg.json`
- `checkpoints/CHECKPOINT_BOARD_TOP_NMS_PIPELINED_V4/run_full_core_nms_pipelined_v1_3.cmd`
- `checkpoints/CHECKPOINT_BOARD_TOP_NMS_PIPELINED_V4/CAM85_C47_BOARD_V4_TIMING_TEST/impl/gwsynthesis/CAM85_C47_BOARD_V4_TIMING_TEST.prj`
- `checkpoints/CHECKPOINT_BOARD_TOP_NMS_PIPELINED_V4/CAM85_C47_BOARD_V4_TIMING_TEST/impl/pnr/CAM85_C47_BOARD_V4_TIMING_TEST.rpt.txt`
- `checkpoints/CHECKPOINT_BOARD_TOP_NMS_PIPELINED_V4/CAM85_C47_BOARD_V4_TIMING_TEST/impl/temp/rtl_parser_arg.json`
- `checkpoints/CHECKPOINT_BOARD_TOP_NMS_PIPELINED_V4_TOOLS/build_board_top_v4.py`
- `checkpoints/CHECKPOINT_BOARD_TOP_NMS_PIPELINED_V4_TOOLS/README_FIRST.txt`
- `checkpoints/CHECKPOINT_BOARD_TOP_NMS_PIPELINED_V4_TOOLS_FIX1/build_board_top_v4.py`
- `checkpoints/CHECKPOINT_BOARD_TOP_NMS_PIPELINED_V4_TOOLS_FIX1/README_FIX1.txt`
- `checkpoints/CHECKPOINT_BOARD_TOP_SNAPSHOT_V6/README_V6.txt`
- `checkpoints/CHECKPOINT_BOARD_TOP_SNAPSHOT_V6/run_full_core_bypass_sim_v6.cmd`
- `checkpoints/CHECKPOINT_BOARD_TOP_SNAPSHOT_V6/CAM85_C47_BOARD_V6_SNAPSHOT_TEST/impl/gwsynthesis/CAM85_C47_BOARD_V6_SNAPSHOT_TEST.prj`
- `checkpoints/CHECKPOINT_BOARD_TOP_SNAPSHOT_V6/CAM85_C47_BOARD_V6_SNAPSHOT_TEST/impl/pnr/CAM85_C47_BOARD_V6_SNAPSHOT_TEST.rpt.txt`
- `checkpoints/CHECKPOINT_BOARD_TOP_SNAPSHOT_V6/CAM85_C47_BOARD_V6_SNAPSHOT_TEST/impl/temp/rtl_parser_arg.json`
- `checkpoints/CHECKPOINT_BOARD_TOP_SNAPSHOT_V6_1_WARMUP/CAM85_C47_BOARD_V6_1_WARMUP_TEST/impl/gwsynthesis/CAM85_C47_BOARD_V6_1_WARMUP_TEST.prj`
- `checkpoints/CHECKPOINT_BOARD_TOP_SNAPSHOT_V6_1_WARMUP/CAM85_C47_BOARD_V6_1_WARMUP_TEST/impl/pnr/CAM85_C47_BOARD_V6_1_WARMUP_TEST.rpt.txt`
- `checkpoints/CHECKPOINT_BOARD_TOP_SNAPSHOT_V6_1_WARMUP/CAM85_C47_BOARD_V6_1_WARMUP_TEST/impl/temp/rtl_parser_arg.json`
