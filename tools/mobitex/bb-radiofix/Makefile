# Builds radiofix.dll for the BlackBerry 957 (Mobitex) with the handheld SDK 2.0 SP3 for Linux.
#   make BB_SDK=<dir with include/ and lib/> [BUILD=<output dir>]

BB_SDK ?=
BUILD ?= /tmp/bb-radiofix
CROSS ?= i686-w64-mingw32-

# The handheld has an Intel 386: no later instructions, no floating point.
DEVICE_CFLAGS = -Wall -Wextra -march=i386 -mno-sse -mno-mmx -msoft-float -Os -ffreestanding -fno-common \
	-fno-asynchronous-unwind-tables -fno-ident -fno-stack-protector \
	-fno-zero-initialized-in-bss -isystem "$(BB_SDK)/include"
DEVICE_LDFLAGS = -shared -nostdlib -Wl,-e,__DllMainCRTStartup@12 -Wl,--subsystem,windows:4.0 \
	-Wl,--image-base,0x10000000 -Wl,--section-alignment,0x1000 -Wl,--file-alignment,0x1000 \
	-Wl,--stack,0x100000 -Wl,--major-image-version,0 -Wl,--major-os-version,4 \
	-Wl,--disable-dynamicbase -Wl,--disable-nxcompat -Wl,--strip-all

all: $(BUILD)/radiofix.dll

# The start-up object of the SDK has linker options inside that ld does not know. They are removed here:
# radiofix.def exports RimHeader, and the .CRT tables go into .data under their sorted names.
$(BUILD)/radiofix.dll: radiofix.c radiofix.def Makefile
	@test -n "$(BB_SDK)" || { echo "set BB_SDK to the SDK directory with include/ and lib/"; exit 1; }
	mkdir -p "$(BUILD)"
	$(CROSS)gcc $(DEVICE_CFLAGS) -c -o "$(BUILD)/radiofix.o" radiofix.c
	$(CROSS)objcopy --remove-section .drectve $(foreach s,XCA XCZ XIA XIZ XPA XPZ XTA XTZ,\
		--rename-section '.CRT$$$(s)=.data$$$(s)') "$(BB_SDK)/lib/OSEntry.obj" "$(BUILD)/OSEntry.o"
	$(CROSS)gcc $(DEVICE_LDFLAGS) -o "$@" "$(BUILD)/radiofix.o" "$(BUILD)/OSEntry.o" radiofix.def \
		"$(BB_SDK)/lib/rimos.lib"
	@! $(CROSS)objdump -h "$@" | grep -q '\.bss' || \
		{ rm "$@"; echo "the handheld has no .bss: give every variable an initial value"; exit 1; }

clean:
	rm -f "$(BUILD)/radiofix.o" "$(BUILD)/OSEntry.o" "$(BUILD)/radiofix.dll"

.PHONY: all clean
