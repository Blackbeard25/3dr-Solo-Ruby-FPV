# GNU make build for the artoo (3DR Solo controller) STM32F103 firmware.
#
# The upstream project builds with `tup` (see Tupfile, still present);
# this Makefile produces the same artoo.elf/.bin/.hex with nothing but
# arm-none-eabi-gcc, make and python3 + pillow.
#
#   make                      # stock behaviour + RubyFPV host extensions
#   make CRSF_OUT=1           # also emit CRSF (ELRS) on UART4 / PC10
#   make BOARD=2              # build for an older board rev (see src/board.h)
#
PROJECT  := artoo
PREFIX   ?= arm-none-eabi-
CXX      := $(PREFIX)g++
OBJCOPY  := $(PREFIX)objcopy
SIZE     := $(PREFIX)size
PYTHON   ?= python3

OBJDIR   := build
ARCH     := -mthumb -mcpu=cortex-m3 -msoft-float

CPPFLAGS := -Os -ggdb -Wall -Wundef -DMAVLINK_COMM_NUM_BUFFERS=1 -Isrc -I$(OBJDIR)
CXXFLAGS := -std=gnu++11 -Wextra -Wshadow -Wredundant-decls \
            -fno-common -ffunction-sections -fdata-sections -ffast-math \
            -fno-exceptions -fno-threadsafe-statics -fno-rtti
# The 2015-era sources trip several warnings that newer GCCs added;
# keep them visible but non-fatal. Set WERROR=1 to restore -Werror.
CXXFLAGS += -Wno-address-of-packed-member -Wno-class-memaccess \
            -Wno-implicit-fallthrough -Wno-cast-function-type \
            -Wno-stringop-truncation -Wno-array-bounds -Wno-volatile
# extra defines from the command line, e.g. EXTRA_CPPFLAGS=-DARTOO_CRSF_FULL_DUPLEX=1
CPPFLAGS += $(EXTRA_CPPFLAGS)
ifeq ($(WERROR),1)
CPPFLAGS += -Werror
endif
ifdef BOARD
CPPFLAGS += -DBOARD=$(BOARD)
endif
ifeq ($(CRSF_OUT),1)
CPPFLAGS += -DARTOO_CRSF_OUT=1
PROJECT  := artoo-crsf
OBJDIR   := build-crsf
CPPFLAGS := $(subst -Ibuild,-Ibuild-crsf,$(CPPFLAGS))
endif

LDFLAGS  := --static --specs=nano.specs --specs=nosys.specs -nostartfiles -u _printf_float \
            -Tsrc/ldscript.ld -Wl,-Map=$(OBJDIR)/$(PROJECT).map,--cref,--gc-sections,-u,IVT
LDLIBS   := -lm

SRCS     := $(wildcard src/*.cpp) $(wildcard src/stm32/*.cpp)
SRCS     := $(filter-out src/resources-gen.cpp,$(SRCS))
OBJS     := $(patsubst src/%.cpp,$(OBJDIR)/%.o,$(SRCS)) \
            $(OBJDIR)/resources-gen.o $(OBJDIR)/version.o

VERSION  ?= $(shell git describe --tags --always --dirty 2>/dev/null || echo unknown)

all: $(PROJECT).bin $(PROJECT).hex
	@$(SIZE) $(PROJECT).elf

$(OBJDIR)/resources-gen.cpp $(OBJDIR)/resources-gen.h: resources/assets.cfg tools/assetgen.py
	@mkdir -p $(OBJDIR)
	$(PYTHON) tools/assetgen.py resources/assets.cfg $(OBJDIR)

$(OBJDIR)/version.cpp: FORCE
	@mkdir -p $(OBJDIR)
	@printf '#include "version.h"\nconst char* Version::str() {return "%s";}\n' "$(VERSION)" > $@.tmp
	@cmp -s $@.tmp $@ || mv $@.tmp $@; rm -f $@.tmp

$(OBJDIR)/%.o: src/%.cpp $(OBJDIR)/resources-gen.h
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $(ARCH) -MMD -MP -c $< -o $@

$(OBJDIR)/%.o: $(OBJDIR)/%.cpp $(OBJDIR)/resources-gen.h
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $(ARCH) -MMD -MP -c $< -o $@

$(PROJECT).elf: $(OBJS)
	$(CXX) $(LDFLAGS) $(ARCH) $^ $(LDLIBS) -o $@

%.bin: %.elf
	$(OBJCOPY) -O binary $< $@

%.hex: %.elf
	$(OBJCOPY) -O ihex $< $@

clean:
	rm -rf $(OBJDIR) $(PROJECT).elf $(PROJECT).bin $(PROJECT).hex

.PHONY: all clean FORCE
-include $(OBJS:.o=.d)
