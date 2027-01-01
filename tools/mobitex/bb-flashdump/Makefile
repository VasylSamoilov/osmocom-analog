# Builds flashcopy.dll for the BlackBerry 957 (Mobitex) with the handheld SDK 2.0 SP3 for Linux.
# It is only needed for "flashdump.py copy --link program".
#   make BB_SDK=<dir with include/ and lib/> [BUILD=<output dir>]
#   make test    the PC side against simulated handhelds, no SDK needed

BB_SDK ?=
BUILD ?= /tmp/bb-flashdump
CROSS ?= i686-w64-mingw32-
PYTHON ?= python3

CC_DEVICE = $(CROSS)gcc
OBJCOPY = $(CROSS)objcopy
OBJDUMP = $(CROSS)objdump

WARN = -Wall -Wextra
# The handheld has an Intel 386: no later instructions, no floating point.
DEVICE_CFLAGS = -march=i386 -mno-sse -mno-mmx -msoft-float -Os -ffreestanding -fno-common \
	-fno-asynchronous-unwind-tables -fno-ident -fno-stack-protector \
	-fno-zero-initialized-in-bss -isystem "$(BB_SDK)/include"
DEVICE_LDFLAGS = -shared -nostdlib -Wl,-e,__DllMainCRTStartup@12 -Wl,--subsystem,windows:4.0 \
	-Wl,--image-base,0x10000000 -Wl,--section-alignment,0x1000 -Wl,--file-alignment,0x1000 \
	-Wl,--stack,0x100000 -Wl,--major-image-version,0 -Wl,--major-os-version,4 \
	-Wl,--disable-dynamicbase -Wl,--disable-nxcompat -Wl,--strip-all

all: $(BUILD)/flashcopy.dll

$(BUILD):
	mkdir -p "$@"

$(BUILD)/flashcopy.o: flashcopy.c Makefile | $(BUILD)
	@test -n "$(BB_SDK)" || { echo "set BB_SDK to the SDK directory with include/ and lib/"; exit 1; }
	$(CC_DEVICE) $(WARN) $(DEVICE_CFLAGS) -c -o "$@" "$<"

# The tables of the start-up code in the .CRT sections must be part of .data, sorted by their names.
$(BUILD)/OSEntry.o: Makefile | $(BUILD)
	$(OBJCOPY) --remove-section .drectve $(foreach s,XCA XCZ XIA XIZ XPA XPZ XTA XTZ,\
		--rename-section '.CRT$$$(s)=.data$$$(s)') "$(BB_SDK)/lib/OSEntry.obj" "$@"

$(BUILD)/flashcopy.dll: $(BUILD)/flashcopy.o $(BUILD)/OSEntry.o flashcopy.def
	$(CC_DEVICE) $(DEVICE_LDFLAGS) -o "$@" $^ "$(BB_SDK)/lib/rimos.lib"
	@$(OBJDUMP) -h "$@"
	@! $(OBJDUMP) -h "$@" | grep -q '\.bss' || \
		{ rm "$@"; echo "the handheld has no .bss: give every variable an initial value"; exit 1; }

test:
	$(PYTHON) -B -m unittest -v test_flashdump

clean:
	rm -f "$(BUILD)"/flashcopy.o "$(BUILD)"/OSEntry.o "$(BUILD)"/flashcopy.dll

.PHONY: all test clean
