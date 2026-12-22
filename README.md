Drone-Detection-CNN-FPGA on Sipeed Tang Primer 25K
Standalone, CPU-less, zero-DRAM real-time small-UAV detection system in pure Verilog RTL on a low-cost Gowin GW5A-LV25 FPGA.
Overview

This repository contains the hardware–software co-design of a handheld, standalone small-UAV detector built on the Sipeed Tang Primer 25K (GW5A-LV25MG121NC1/I0) FPGA with an OV5640 camera and a 1.8" ST7735 SPI TFT display.

100% Pure Verilog RTL (0 CPU, 0 External DRAM): Camera capture, 4×4 box-filter downsampling, shared frame buffer, 4-tile reader, sparse CNN accelerator, hardware ArgMax & 4-Tile NMS, and live TFT overlay all run strictly inside on-chip B-SRAM.
Scale-Preserving 4-Tile (96×96) Pipeline: Extracts four 1:1 overlapped 96×96 tiles (with a 32×72 px central overlap) from 160×120 grayscale frames so small UAVs (12–40 px) remain intact after pooling.
Bit-Exact INT8/Q24 Sparse CNN (C47-FAST): L1 channel-pruned 5-layer CNN (6-10-14-14, 3,737 parameters) quantized to integer-only INT8/Q24, executed on a 3-stage 4-MAC pipeline with dual-bank Ping-Pong B-SRAM and a shared MULT27X36 DSP requantizer.
