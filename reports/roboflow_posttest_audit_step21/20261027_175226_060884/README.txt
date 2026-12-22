STEP21: Post-TEST integrity audit. No TEST rescore.
Do not use TEST results for model selection, threshold or loss tuning.
Float32 Step4 Epoch1 is the final model evaluated under frozen protocol.
Future calibration uses TRAIN-derived inputs only; VAL for diagnosis, TEST not reused.
Quantization/RTL/FPGA acceptance requires new golden and hardware checks.
