# Builds bbclock.dll for the BlackBerry 957 (Mobitex) with the handheld SDK 2.0 SP3 for Linux.
#   make BB_SDK=<dir with include/ and lib/> [BUILD=<output dir>] [MIN_YEAR=<year>]
#   make test    the date arithmetic on the PC, no SDK needed

BB_SDK ?=
BUILD ?= /tmp/bb-clock
CROSS ?= i686-w64-mingw32-
# Received years before this one are moved to the next year from it on with the same calendar.
MIN_YEAR ?= $(shell date +%Y)

CC_DEVICE = $(CROSS)gcc
OBJCOPY = $(CROSS)objcopy
OBJDUMP = $(CROSS)objdump
HOSTCC ?= cc

WARN = -Wall -Wextra
# The handheld has an Intel 386: no later instructions, no floating point.
DEVICE_CFLAGS = -march=i386 -mno-sse -mno-mmx -msoft-float -Os -ffreestanding -fno-common \
	-fno-asynchronous-unwind-tables -fno-ident -fno-stack-protector -fno-zero-initialized-in-bss \
	-isystem "$(BB_SDK)/include" -DMIN_YEAR=$(MIN_YEAR)
DEVICE_LDFLAGS = -shared -nostdlib -Wl,-e,__DllMainCRTStartup@12 -Wl,--subsystem,windows:4.0 \
	-Wl,--image-base,0x10000000 -Wl,--section-alignment,0x1000 -Wl,--file-alignment,0x1000 \
	-Wl,--stack,0x100000 -Wl,--major-image-version,0 -Wl,--major-os-version,4 \
	-Wl,--disable-dynamicbase -Wl,--disable-nxcompat -Wl,--strip-all

all: $(BUILD)/bbclock.dll

$(BUILD):
	mkdir -p "$@"

$(BUILD)/%.o: %.c clockdate.h Makefile | $(BUILD)
	@test -n "$(BB_SDK)" || { echo "set BB_SDK to the SDK directory with include/ and lib/"; exit 1; }
	$(CC_DEVICE) $(WARN) $(DEVICE_CFLAGS) -c -o "$@" "$<"

# The start-up object of the SDK has linker options inside that ld does not know. They are removed here:
# bbclock.def exports RimHeader, and the .CRT tables go into .data under their sorted names.
$(BUILD)/OSEntry.o: Makefile | $(BUILD)
	$(OBJCOPY) --remove-section .drectve $(foreach s,XCA XCZ XIA XIZ XPA XPZ XTA XTZ,\
		--rename-section '.CRT$$$(s)=.data$$$(s)') "$(BB_SDK)/lib/OSEntry.obj" "$@"

$(BUILD)/bbclock.dll: $(BUILD)/bbclock.o $(BUILD)/clockdate.o $(BUILD)/OSEntry.o bbclock.def
	$(CC_DEVICE) $(DEVICE_LDFLAGS) -o "$@" $^ "$(BB_SDK)/lib/rimos.lib"
	$(OBJDUMP) -h "$@"

$(BUILD)/test_clockdate: test_clockdate.c clockdate.c clockdate.h Makefile | $(BUILD)
	$(HOSTCC) -std=gnu11 -O1 -g $(WARN) -DMIN_YEAR=$(MIN_YEAR) -o "$@" test_clockdate.c clockdate.c

test: $(BUILD)/test_clockdate
	"$(BUILD)/test_clockdate"

clean:
	rm -f "$(BUILD)"/bbclock.o "$(BUILD)"/clockdate.o "$(BUILD)"/OSEntry.o "$(BUILD)"/bbclock.dll "$(BUILD)"/test_clockdate

.PHONY: all test clean
