# ==============================================================================
# Host Unit Test Makefile - Compiles pure-C firmware modules natively on PC.
# No STM32 board or Zephyr SDK required for `make test`.
#   make test          Uses standalone radix-2 FFT (fft_host.c, needs only gcc)
#   make test-cmsis    Uses REAL ARM CMSIS-DSP FFT from Zephyr modules:
#                      make test-cmsis CMSIS_DSP=/path/to/modules/lib/cmsis-dsp
# ==============================================================================
CC ?= gcc
SRC = ../../src
CMSIS_DSP ?= ../../../modules/lib/cmsis-dsp

# ---- Target 1: Fast native build with standalone Cooley-Tukey RFFT ----
test: test_main
	./test_main
test_main: test_main.c fft_host.c $(SRC)/cycle.c $(SRC)/dsp.c $(SRC)/cfg.c
	$(CC) -O1 -g -Wall -Wextra -I$(SRC) -o $@ $^ -lm

# ---- Target 2: Cross-check against real ARM CMSIS-DSP transform sources ----
# Compiles the exact arm_rfft_fast_f32 C sources used on Cortex-M4F, with
# stub/cmsis_compiler.h providing GCC/Clang attribute macros.
CMS = $(CMSIS_DSP)/Source/TransformFunctions
TAB = $(CMSIS_DSP)/Source/CommonTables
CMSIS_SRCS = $(CMS)/arm_rfft_fast_f32.c $(CMS)/arm_rfft_fast_init_f32.c $(CMS)/arm_cfft_f32.c \
	$(CMS)/arm_cfft_init_f32.c $(CMS)/arm_cfft_radix8_f32.c $(CMS)/arm_bitreversal2.c \
	$(CMS)/arm_bitreversal.c $(TAB)/arm_common_tables.c $(TAB)/arm_const_structs.c

test-cmsis: test_cmsis
	./test_cmsis
test_cmsis: test_main.c fft_cmsis_host.c $(SRC)/cycle.c $(SRC)/dsp.c $(SRC)/cfg.c
	$(CC) -O1 -g -w -Istub -I$(CMSIS_DSP)/Include -I$(CMSIS_DSP)/PrivateInclude -I$(SRC) -o $@ $^ $(CMSIS_SRCS) -lm

# Remove compiled host test executables and temporary build objects.
clean:
	rm -rf test_main test_cmsis obj
