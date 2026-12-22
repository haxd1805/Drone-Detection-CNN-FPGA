STEP27 locked C47 INT8/Q24 PC NumPy layerwise golden vectors.
Each vector contains input_u8 [96,96], accumulator_s64 [CO,H,W],
pre_requant_s64 (after ReLU and Conv1/2 MaxPool), output_u8 or head_output_s8.
Binary files: input 9216 bytes unsigned U8 HxW in row-major; head 2880 bytes signed S8
as [channel,y,x] C-contiguous. This is NOT the packed/word-swizzled ROM format.
Only TRAIN (no calibration tiles, no uncertain); no VAL/TEST pixels or labels.
PC golden is NOT hardware bit-exact verification; separately compare RTL cycle-accurate outputs.
