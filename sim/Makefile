# Sparrow2 Host-Compiled Co-Simulator (WSL2 Alpine Linux: gcc / clang)
# Authoritative layout & flag rules: sim/DESIGN.md §1, §2.3, §7

CC       ?= gcc
SANITIZE ?= 0
BUILD    ?= build

HAL_SRCS := $(wildcard hal/*.c)
HAL_HDRS := $(wildcard hal/*.h)
HAL_OBJS := $(patsubst hal/%.c,$(BUILD)/hal/%.o,$(HAL_SRCS))

COMMON_FLAGS := -std=c11 -Wall -Wextra -Werror -O2 -g -DFPVOS_HOST_SIM
SAN_FLAGS    :=
SAN_LDFLAGS  :=
ifeq ($(SANITIZE),1)
SAN_FLAGS    := -fsanitize=address,undefined -fno-omit-frame-pointer
SAN_LDFLAGS  := -fsanitize=address,undefined
endif

HAL_CFLAGS := $(COMMON_FLAGS) $(SAN_FLAGS) -I../include -I../gen -Ihal
LDFLAGS    := $(SAN_LDFLAGS)
LDLIBS     := -lm

# Board-specific forced-include flags for M7 core translation units.
# CRITICAL:
#   - Pass -I../dsp/m7, NEVER -I../dsp/m7/l1c (so #include "s2/s2_cm7.h" resolves properly).
#   - For N3 (zv300), force-include hal/n3_contract_override.h BEFORE hal/s2_sim_port.h.
M7_BASE_FLAGS := $(COMMON_FLAGS) $(SAN_FLAGS) -I../include -I../gen -I../dsp/m7 -Ihal
CFLAGS_G3     := $(M7_BASE_FLAGS) -include hal/s2_sim_port.h
CFLAGS_N3     := $(M7_BASE_FLAGS) -DFPVOS_SIM_BOARD_N3 -include hal/n3_contract_override.h -include hal/s2_sim_port.h
CFLAGS_N3RX   := $(CFLAGS_N3) -DFPVOS_SIM_RX_ONLY=1

M7_BOARDS := g3 n3 n3rx
M7_CORES  := ap cp l1c

M7_OBJS_G3   := $(addprefix $(BUILD)/m7/g3/,$(addsuffix _fpvos_sim.o,$(M7_CORES)))
M7_OBJS_N3   := $(addprefix $(BUILD)/m7/n3/,$(addsuffix _fpvos_sim.o,$(M7_CORES)))
M7_OBJS_N3RX := $(addprefix $(BUILD)/m7/n3rx/,$(addsuffix _fpvos_sim.o,$(M7_CORES)))
M7_OBJS      := $(M7_OBJS_G3) $(M7_OBJS_N3) $(M7_OBJS_N3RX)

W2_TEST_BINS := $(BUILD)/tests/w2_hal_bus_test $(BUILD)/tests/w2_mmio_rxdfe_test

# --- Wave 3 (Cores, USB Seam, Service Kernels & s2_loader.c) ---
# NOTE: sim_usb and service/s2_loader.c compile WITHOUT force-including hal/s2_sim_port.h.
CORES_SRCS := $(wildcard cores/*.c)
CORES_HDRS := $(wildcard cores/*.h)
CORES_OBJS := $(patsubst cores/%.c,$(BUILD)/cores/%.o,$(CORES_SRCS))

USB_SRCS := $(wildcard usb/*.c)
USB_HDRS := $(wildcard usb/*.h)
USB_OBJS := $(patsubst usb/%.c,$(BUILD)/usb/%.o,$(USB_SRCS))

SVC_NAMES := ar8030_dsp_rx ar8030_burst ar8030_rx_wide ar8030_ldpc ar8030_tx \
             ar8030_osd open8030_mac open8030_dev s2_loader
SVC_OBJS  := $(addprefix $(BUILD)/svc/,$(addsuffix .o,$(SVC_NAMES)))

W3_CFLAGS    := $(COMMON_FLAGS) $(SAN_FLAGS) -I../include -I../gen -Ihal -Icores -Iusb \
                -DFPVOS_SIM_USB -DFPVOS_BURST_LIB
W3_LDLIBS    := -lm -lpthread
W3_DEPS      := $(HAL_OBJS) $(CORES_OBJS) $(USB_OBJS) $(SVC_OBJS) $(M7_OBJS_G3)
W3_TEST_BINS := $(BUILD)/tests/w3_boot_ipc_test $(BUILD)/tests/w3_usb_loader_test $(BUILD)/tests/w3_cp_mrc_dsp_test

# --- Wave 4 (Air Unit, RF Channel & Closed-Loop E2E Tests for G3 / N3 / N3-RX-only) ---
AIR_SRCS := $(wildcard air/*.c)
AIR_HDRS := $(wildcard air/*.h)
AIR_OBJS := $(patsubst air/%.c,$(BUILD)/air/%.o,$(AIR_SRCS))

W4_CFLAGS      := $(W3_CFLAGS) -Iair
W4_CFLAGS_N3   := $(W4_CFLAGS) -DFPVOS_SIM_BOARD_N3 -include hal/n3_contract_override.h
W4_CFLAGS_N3RX := $(W4_CFLAGS_N3) -DFPVOS_SIM_RX_ONLY=1

SVC_OBJS_N3   := $(filter-out $(BUILD)/svc/ar8030_tx.o,$(SVC_OBJS)) $(BUILD)/svc_n3/ar8030_tx.o
SVC_OBJS_N3RX := $(filter-out $(BUILD)/svc/ar8030_tx.o,$(SVC_OBJS)) $(BUILD)/svc_n3rx/ar8030_tx.o

W4_DEPS_G3   := $(HAL_OBJS) $(CORES_OBJS) $(USB_OBJS) $(AIR_OBJS) $(SVC_OBJS) $(M7_OBJS_G3)
W4_DEPS_N3   := $(HAL_OBJS) $(CORES_OBJS) $(USB_OBJS) $(AIR_OBJS) $(SVC_OBJS_N3) $(M7_OBJS_N3)
W4_DEPS_N3RX := $(HAL_OBJS) $(CORES_OBJS) $(USB_OBJS) $(AIR_OBJS) $(SVC_OBJS_N3RX) $(M7_OBJS_N3RX)

W4_TEST_BINS := $(BUILD)/tests/w4_e2e_link_test_g3 \
                $(BUILD)/tests/w4_e2e_link_test_n3 \
                $(BUILD)/tests/w4_hop_width_fade_test_g3 \
                $(BUILD)/tests/w4_hop_width_fade_test_n3 \
                $(BUILD)/tests/w4_n3_rxonly_test \
                $(BUILD)/tests/w4_stream_test_g3 \
                $(BUILD)/tests/w4_stream_test_n3

# The bridge with what w4_stream_test.c needs inside it (tests/w4_stream_ap.c) in place of ap_fpvos_sim.o
W4_STREAM_DEPS_G3 := $(filter-out %/ap_fpvos_sim.o,$(W4_DEPS_G3)) $(BUILD)/m7/g3/w4_stream_ap.o
W4_STREAM_DEPS_N3 := $(filter-out %/ap_fpvos_sim.o,$(W4_DEPS_N3)) $(BUILD)/m7/n3/w4_stream_ap.o

.PHONY: all hal m7-objs cores usb air test-w2 test-w3 test-w4 test clean \
        w3_boot_ipc_test w3_usb_loader_test w3_cp_mrc_dsp_test \
        w4_e2e_link_test_g3 w4_e2e_link_test_n3 \
        w4_hop_width_fade_test_g3 w4_hop_width_fade_test_n3 \
        w4_n3_rxonly_test w4_stream_test_g3 w4_stream_test_n3

all: hal m7-objs

# --- HAL ---
hal: $(HAL_OBJS)

$(BUILD)/hal/%.o: hal/%.c $(HAL_HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(HAL_CFLAGS) -c -o $@ $<

# --- M7 Core Translation Units (3 cores x 3 board configs = 9 objects) ---
m7-objs: $(M7_OBJS)

# G3 (zv902)
$(BUILD)/m7/g3/ap_fpvos_sim.o: ../dsp/m7/ap_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_G3) -c -o $@ $<

$(BUILD)/m7/g3/cp_fpvos_sim.o: ../dsp/m7/cp_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_G3) -c -o $@ $<

$(BUILD)/m7/g3/l1c_fpvos_sim.o: ../dsp/m7/l1c_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_G3) -c -o $@ $<

# N3 (zv300)
$(BUILD)/m7/n3/ap_fpvos_sim.o: ../dsp/m7/ap_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_N3) -c -o $@ $<

$(BUILD)/m7/n3/cp_fpvos_sim.o: ../dsp/m7/cp_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_N3) -c -o $@ $<

$(BUILD)/m7/n3/l1c_fpvos_sim.o: ../dsp/m7/l1c_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_N3) -c -o $@ $<

# N3 RX-only (zv300, TG_S2DSP_TX_LIVE=0)
$(BUILD)/m7/n3rx/ap_fpvos_sim.o: ../dsp/m7/ap_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_N3RX) -c -o $@ $<

$(BUILD)/m7/n3rx/cp_fpvos_sim.o: ../dsp/m7/cp_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_N3RX) -c -o $@ $<

$(BUILD)/m7/n3rx/l1c_fpvos_sim.o: ../dsp/m7/l1c_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_N3RX) -c -o $@ $<

# --- Wave 2 Tests ---
$(BUILD)/tests/w2_hal_bus_test: tests/w2_hal_bus_test.c $(HAL_OBJS)
	@mkdir -p $(dir $@)
	$(CC) $(HAL_CFLAGS) $(LDFLAGS) -o $@ tests/w2_hal_bus_test.c $(HAL_OBJS) $(LDLIBS)

$(BUILD)/tests/w2_mmio_rxdfe_test: tests/w2_mmio_rxdfe_test.c $(HAL_OBJS)
	@mkdir -p $(dir $@)
	$(CC) $(HAL_CFLAGS) $(LDFLAGS) -o $@ tests/w2_mmio_rxdfe_test.c $(HAL_OBJS) $(LDLIBS)

test-w2: hal m7-objs $(W2_TEST_BINS)
	$(BUILD)/tests/w2_hal_bus_test
	$(BUILD)/tests/w2_mmio_rxdfe_test
	sh tests/w2_arm_parity.sh

# --- Wave 3: Cores, USB Seam, Service Libraries & Tests ---
cores: $(CORES_OBJS)

$(BUILD)/cores/%.o: cores/%.c $(CORES_HDRS) $(HAL_HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(W3_CFLAGS) -c -o $@ $<

usb: $(USB_OBJS)

$(BUILD)/usb/%.o: usb/%.c $(USB_HDRS) $(HAL_HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(W3_CFLAGS) -c -o $@ $<

$(BUILD)/svc/%.o: ../service/%.c
	@mkdir -p $(dir $@)
	$(CC) $(W3_CFLAGS) -c -o $@ $<

$(BUILD)/svc_n3/ar8030_tx.o: ../service/ar8030_tx.c
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS_N3) -c -o $@ $<

$(BUILD)/svc_n3rx/ar8030_tx.o: ../service/ar8030_tx.c
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS_N3RX) -c -o $@ $<

$(BUILD)/tests/w3_boot_ipc_test: tests/w3_boot_ipc_test.c $(W3_DEPS)
	@mkdir -p $(dir $@)
	$(CC) $(W3_CFLAGS) $(LDFLAGS) -o $@ tests/w3_boot_ipc_test.c $(W3_DEPS) $(W3_LDLIBS)

$(BUILD)/tests/w3_usb_loader_test: tests/w3_usb_loader_test.c $(W3_DEPS)
	@mkdir -p $(dir $@)
	$(CC) $(W3_CFLAGS) $(LDFLAGS) -o $@ tests/w3_usb_loader_test.c $(W3_DEPS) $(W3_LDLIBS)

$(BUILD)/tests/w3_cp_mrc_dsp_test: tests/w3_cp_mrc_dsp_test.c $(W3_DEPS)
	@mkdir -p $(dir $@)
	$(CC) $(W3_CFLAGS) $(LDFLAGS) -o $@ tests/w3_cp_mrc_dsp_test.c $(W3_DEPS) $(W3_LDLIBS)

w3_boot_ipc_test: $(BUILD)/tests/w3_boot_ipc_test
w3_usb_loader_test: $(BUILD)/tests/w3_usb_loader_test
w3_cp_mrc_dsp_test: $(BUILD)/tests/w3_cp_mrc_dsp_test

test-w3: hal m7-objs cores usb $(SVC_OBJS) $(W3_TEST_BINS)
	$(BUILD)/tests/w3_boot_ipc_test
	$(BUILD)/tests/w3_usb_loader_test
	$(BUILD)/tests/w3_cp_mrc_dsp_test

# --- Wave 4: Air Unit, RF Channel & Closed-Loop E2E Tests ---
air: $(AIR_OBJS)

$(BUILD)/air/%.o: air/%.c $(AIR_HDRS) $(HAL_HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS) -c -o $@ $<

$(BUILD)/tests/w4_e2e_link_test_g3: tests/w4_e2e_link_test.c $(W4_DEPS_G3)
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS) $(LDFLAGS) -o $@ tests/w4_e2e_link_test.c $(W4_DEPS_G3) $(W3_LDLIBS)

$(BUILD)/tests/w4_e2e_link_test_n3: tests/w4_e2e_link_test.c $(W4_DEPS_N3)
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS_N3) $(LDFLAGS) -o $@ tests/w4_e2e_link_test.c $(W4_DEPS_N3) $(W3_LDLIBS)

$(BUILD)/tests/w4_hop_width_fade_test_g3: tests/w4_hop_width_fade_test.c $(W4_DEPS_G3)
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS) $(LDFLAGS) -o $@ tests/w4_hop_width_fade_test.c $(W4_DEPS_G3) $(W3_LDLIBS)

$(BUILD)/tests/w4_hop_width_fade_test_n3: tests/w4_hop_width_fade_test.c $(W4_DEPS_N3)
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS_N3) $(LDFLAGS) -o $@ tests/w4_hop_width_fade_test.c $(W4_DEPS_N3) $(W3_LDLIBS)

$(BUILD)/tests/w4_n3_rxonly_test: tests/w4_n3_rxonly_test.c $(W4_DEPS_N3RX)
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS_N3RX) $(LDFLAGS) -o $@ tests/w4_n3_rxonly_test.c $(W4_DEPS_N3RX) $(W3_LDLIBS)

$(BUILD)/m7/g3/w4_stream_ap.o: tests/w4_stream_ap.c tests/w4_stream_ap.h ../dsp/m7/ap_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_G3) -c -o $@ $<

$(BUILD)/m7/n3/w4_stream_ap.o: tests/w4_stream_ap.c tests/w4_stream_ap.h ../dsp/m7/ap_fpvos.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS_N3) -c -o $@ $<

$(BUILD)/tests/w4_stream_test_g3: tests/w4_stream_test.c tests/w4_stream_ap.h $(W4_STREAM_DEPS_G3)
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS) $(LDFLAGS) -o $@ tests/w4_stream_test.c $(W4_STREAM_DEPS_G3) $(W3_LDLIBS)

$(BUILD)/tests/w4_stream_test_n3: tests/w4_stream_test.c tests/w4_stream_ap.h $(W4_STREAM_DEPS_N3)
	@mkdir -p $(dir $@)
	$(CC) $(W4_CFLAGS_N3) $(LDFLAGS) -o $@ tests/w4_stream_test.c $(W4_STREAM_DEPS_N3) $(W3_LDLIBS)

w4_e2e_link_test_g3: $(BUILD)/tests/w4_e2e_link_test_g3
w4_e2e_link_test_n3: $(BUILD)/tests/w4_e2e_link_test_n3
w4_hop_width_fade_test_g3: $(BUILD)/tests/w4_hop_width_fade_test_g3
w4_hop_width_fade_test_n3: $(BUILD)/tests/w4_hop_width_fade_test_n3
w4_n3_rxonly_test: $(BUILD)/tests/w4_n3_rxonly_test
w4_stream_test_g3: $(BUILD)/tests/w4_stream_test_g3
w4_stream_test_n3: $(BUILD)/tests/w4_stream_test_n3

test-w4: hal m7-objs cores usb air $(SVC_OBJS) $(SVC_OBJS_N3) $(SVC_OBJS_N3RX) $(W4_TEST_BINS)
	$(BUILD)/tests/w4_e2e_link_test_g3
	$(BUILD)/tests/w4_e2e_link_test_n3
	$(BUILD)/tests/w4_hop_width_fade_test_g3
	$(BUILD)/tests/w4_hop_width_fade_test_n3
	$(BUILD)/tests/w4_n3_rxonly_test
	$(BUILD)/tests/w4_stream_test_g3
	$(BUILD)/tests/w4_stream_test_n3

test: test-w2 test-w3 test-w4

clean:
	rm -rf $(BUILD)
