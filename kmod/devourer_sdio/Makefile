# Out-of-tree build of the SDIO pass-through shim.
#
#   make KSRC=/path/to/configured/kernel ARCH=arm64 CROSS_COMPILE=aarch64-...-
#
# KSRC must be the tree (or headers) the target kernel was built from: the
# module's vermagic has to match the running kernel.
obj-m := devourer_sdio.o

KSRC ?= /lib/modules/$(shell uname -r)/build

all:
	$(MAKE) -C $(KSRC) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KSRC) M=$(CURDIR) clean
