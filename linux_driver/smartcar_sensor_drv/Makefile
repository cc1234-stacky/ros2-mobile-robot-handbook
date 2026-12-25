obj-m += smartcar_sensor.o

KDIR ?= /lib/modules/$(shell uname -r)/build
PWD  := $(shell pwd)

.PHONY: all clean dtbo test-app

all:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

dtbo:
	dtc -@ -I dts -O dtb -o smartcar-carrier-v2.dtbo smartcar-carrier-v2.dts

test-app:
	$(CC) -std=c11 -Wall -Wextra -Werror -O2 -o test_smartcar_dev test_smartcar_dev.c

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean
	rm -f smartcar-carrier-v2.dtbo test_smartcar_dev
