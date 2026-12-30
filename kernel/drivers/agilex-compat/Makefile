KDIR ?= /lib/modules/$(shell uname -r)/build
PWD := $(shell pwd)

.PHONY: all modules clean

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

modules: all

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
