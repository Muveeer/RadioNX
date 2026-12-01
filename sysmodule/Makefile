.SUFFIXES:
.DEFAULT_GOAL := all
ifeq ($(strip $(DEVKITPRO)),)
$(error "Please set DEVKITPRO")
endif

TOPDIR ?= $(CURDIR)
include $(DEVKITPRO)/libnx/switch_rules

TARGET      := radionx
BUILD       := build
SOURCES     := source
INCLUDES    := source ../ipc
CONFIG_JSON := radionx.json
DR_MP3_HEADER := $(TOPDIR)/source/dr_mp3.h
DR_MP3_URL    := https://raw.githubusercontent.com/mackron/dr_libs/master/dr_mp3.h

ARCH    := -march=armv8-a+crc+crypto -mtune=cortex-a57 -mtp=soft -fPIE
CFLAGS  := -O2 -g -Wall -Wno-missing-field-initializers -ffunction-sections -fdata-sections $(ARCH)
CFLAGS  += $(INCLUDE)
CXXFLAGS:= $(CFLAGS) -std=gnu++17 -fno-rtti -fno-exceptions
ASFLAGS := -g $(ARCH)
LDFLAGS := -specs=$(DEVKITPRO)/libnx/switch.specs -g $(ARCH) -Wl,--gc-sections,-Map,$(notdir $*.map)
LIBS    := -lnx
LIBDIRS := $(DEVKITPRO)/libnx

$(DR_MP3_HEADER):
	@mkdir -p "$(dir $@)"
	@command -v curl >/dev/null 2>&1 || (echo "curl is required to fetch dr_mp3.h"; exit 1)
	@echo "Fetching dr_mp3.h from upstream dr_libs..."
	@curl -fL --retry 3 --retry-delay 1 -o "$@.tmp" "$(DR_MP3_URL)"
	@grep -q 'DR_MP3_IMPLEMENTATION' "$@.tmp" || (rm -f "$@.tmp"; echo "Downloaded dr_mp3.h failed validation"; exit 1)
	@mv "$@.tmp" "$@"

ifneq ($(BUILD),$(notdir $(CURDIR)))
export OUTPUT := $(CURDIR)/$(TARGET)
export TOPDIR := $(CURDIR)
export VPATH  := $(foreach dir,$(SOURCES),$(CURDIR)/$(dir))
CFILES   := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.c)))
CPPFILES := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
export LD := $(CXX)
export OFILES := $(CPPFILES:.cpp=.o) $(CFILES:.c=.o)
export DEPSDIR := $(CURDIR)/$(BUILD)
export INCLUDE := $(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
                  $(foreach dir,$(LIBDIRS),-I$(dir)/include) -I$(CURDIR)/$(BUILD)
export LIBPATHS := $(foreach dir,$(LIBDIRS),-L$(dir)/lib)
export APP_JSON := $(TOPDIR)/$(CONFIG_JSON)
.PHONY: all clean $(BUILD)
all: $(BUILD)
$(BUILD):
	@[ -d $@ ] || mkdir -p $@
	@$(MAKE) --no-print-directory -C $@ -f $(CURDIR)/Makefile
clean:
	@rm -rf $(BUILD) $(TARGET).nsp $(TARGET).nso $(TARGET).npdm $(TARGET).elf $(TARGET).map
else
DEPENDS := $(OFILES:.o=.d)
all: $(OUTPUT).nsp
$(OUTPUT).nsp: $(OUTPUT).nso $(OUTPUT).npdm
$(OUTPUT).nso: $(OUTPUT).elf
stream.o: $(DR_MP3_HEADER)
$(OUTPUT).elf: $(DR_MP3_HEADER) $(OFILES)
-include $(DEPENDS)
endif
