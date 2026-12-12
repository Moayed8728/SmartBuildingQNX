# SmartBuildingQNX -- unified Makefile (Momentics "Makefile project" compatible)
#
#   make                       -> QNX x86_64 debug build (qcc), 4 executables
#   make BUILD_PROFILE=release -> optimised build
#   make HOST=1                -> POSIX test build with g++ (logic tests only, NOT QNX evidence)
#
# Outputs in build/$(PLATFORM)-$(BUILD_PROFILE)/ :
#   SmartBuildingQNX        launcher used by the Momentics Run configuration
#   edge_node               Process 1: sensor_node (M1) + actuator_ctrl/watchdog (M2) + EMS
#   ipc_security_broker     Process 2: QNX IPC & security gateway (M3)
#   telemetry_genai_client  Process 3: telemetry + GenAI host bridge + fault injection (M4)

ARTIFACT = SmartBuildingQNX
PLATFORM ?= x86_64
BUILD_PROFILE ?= debug

ifeq ($(HOST),1)
CONFIG_NAME ?= host-$(BUILD_PROFILE)
CXX  = g++
LD   = g++
LIBS_all = -lpthread -lm
CXXFLAGS_all = -std=gnu++17 -D_GNU_SOURCE -D_POSIX_C_SOURCE=200809L
else
CONFIG_NAME ?= $(PLATFORM)-$(BUILD_PROFILE)
CXX  = q++ -Vgcc_nto$(PLATFORM)
LD   = q++ -Vgcc_nto$(PLATFORM)
LIBS_all = -lm -lsocket
# QNX 8 needs explicit feature-test macros in strict C++ mode for
# clock_gettime, POSIX timers/condition variables, sigaction, inet_pton,
# pthread_setname_np and QNX pulse event helpers (SIGEV_PULSE_INIT).
CXXFLAGS_all = -std=gnu++17 -D_POSIX_C_SOURCE=200809L -D_QNX_SOURCE
endif

OUTPUT_DIR = build/$(CONFIG_NAME)
TARGET = $(OUTPUT_DIR)/$(ARTIFACT)

INCLUDES = -Isrc/common -Isrc/edge

CXXFLAGS_release += -O2
CXXFLAGS_debug   += -g -O1
CXXFLAGS_profile += -g -O1 -finstrument-functions
LIBS_profile    += -lprofilingS
CXXFLAGS_all += -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers -fmessage-length=0
CXXFLAGS_all += $(CXXFLAGS_$(BUILD_PROFILE))
LIBS_all    += $(LIBS_$(BUILD_PROFILE))
DEPS = -MMD -MP

COMMON_SRCS = $(wildcard src/common/*.cpp)
EDGE_SRCS   = $(wildcard src/edge/*.cpp)
BROKER_SRCS = $(wildcard src/broker/*.cpp)
TELEM_SRCS  = $(wildcard src/telemetry/*.cpp)
MODULE_SRCS = $(COMMON_SRCS) $(EDGE_SRCS) $(BROKER_SRCS) $(TELEM_SRCS)

obj = $(addprefix $(OUTPUT_DIR)/,$(addsuffix .o,$(basename $(1))))
COMMON_OBJS = $(call obj,$(COMMON_SRCS))
EDGE_OBJS   = $(call obj,$(EDGE_SRCS))
BROKER_OBJS = $(call obj,$(BROKER_SRCS))
TELEM_OBJS  = $(call obj,$(TELEM_SRCS))
MODULE_OBJS = $(call obj,$(MODULE_SRCS))

BINS = $(TARGET) $(OUTPUT_DIR)/edge_node $(OUTPUT_DIR)/ipc_security_broker $(OUTPUT_DIR)/telemetry_genai_client

all: $(BINS)

$(OUTPUT_DIR)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) -c $(DEPS) -o $@ $(INCLUDES) $(CXXFLAGS_all) $(CXXFLAGS) $<

$(TARGET): $(MODULE_OBJS) $(call obj,src/apps/SmartBuildingQNX.cpp)
	$(CXX) -o $@ $^ $(LIBS_all)

$(OUTPUT_DIR)/edge_node: $(COMMON_OBJS) $(EDGE_OBJS) $(call obj,src/apps/main_edge_node.cpp)
	$(CXX) -o $@ $^ $(LIBS_all)

$(OUTPUT_DIR)/ipc_security_broker: $(COMMON_OBJS) $(BROKER_OBJS) $(call obj,src/apps/main_ipc_security_broker.cpp)
	$(CXX) -o $@ $^ $(LIBS_all)

$(OUTPUT_DIR)/telemetry_genai_client: $(COMMON_OBJS) $(TELEM_OBJS) $(call obj,src/apps/main_telemetry_genai_client.cpp)
	$(CXX) -o $@ $^ $(LIBS_all)

clean:
	rm -fr $(OUTPUT_DIR)

# Fast equation/plant tests; no virtual QNX needed.
TEST_OBJS = $(call obj,tests/test_paper_models.cpp)
$(OUTPUT_DIR)/test_paper_models: $(COMMON_OBJS) \
    $(OUTPUT_DIR)/src/edge/building_model.o \
    $(OUTPUT_DIR)/src/edge/external_feeds.o $(TEST_OBJS)
	$(CXX) -o $@ $^ $(LIBS_all)

test: $(OUTPUT_DIR)/test_paper_models
	$(OUTPUT_DIR)/test_paper_models

rebuild: clean all

.PHONY: all clean rebuild test
-include $(MODULE_OBJS:%.o=%.d)
