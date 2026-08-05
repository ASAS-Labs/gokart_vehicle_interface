# Out-of-tree build of the ch341 USB-serial driver for JetPack 6 / L4T R36.5.
#
# JetPack does not ship ch341.ko (CONFIG_USB_SERIAL_CH341 is not set), so the
# Waveshare USB-CAN-A (CH340, 1a86:7523) never gets a /dev/ttyUSB* node.
# ch341.c is taken verbatim from stable v5.15.185 to match the running kernel.

obj-m += ch341.o

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean

.PHONY: all clean
