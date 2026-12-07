# ==============================================================================
# CMakeLists.txt - Top-level Zephyr out-of-tree application build script.
# Target board: ST Nucleo-F446RE (`west build -b nucleo_f446re grid_monitor`).
# ==============================================================================
cmake_minimum_required(VERSION 3.20.0)

# Locate Zephyr RTOS build system via $ZEPHYR_BASE (set by env_firmware.sh).
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(grid_monitor)

# Register all firmware C translation units:
#   - Boot & config:     main.c, cfg.c
#   - Pure-C DSP math:   cycle.c, dsp.c, fft_port.c
#   - Hardware/RTOS:     sampler.c, protect.c, dsp_task.c
#   - Flash & UI:        logstore.c, telemetry.c, grid_shell.c
target_sources(app PRIVATE
	src/main.c
	src/cfg.c
	src/cycle.c
	src/dsp.c
	src/fft_port.c
	src/sampler.c
	src/protect.c
	src/dsp_task.c
	src/logstore.c
	src/telemetry.c
	src/grid_shell.c
)

# Expose `src/` headers cleanly across all application modules.
target_include_directories(app PRIVATE src)
