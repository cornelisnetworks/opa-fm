CC=gcc
CFLAGS=-D__X86_64__ -DCPU_LE -DLINUX -DIB_STACK_OPENIB -DSTL_CONGEXCH_ENABLE -DSTL_HIERARCHICAL_ENABLE -I/usr/include/opamgt -Wall -g

LIBS=-lopamgt \
	 -libverbs \
	 -libumad \
	 -lssl

SOURCES := $(shell ls *.c)

APPS := $(SOURCES:%.c=%)

.PHONY: all
all: $(APPS)

#default rule for all apps
% : %.c
	$(CC) $(CFLAGS) $^ -o $@ $(LIBS)

.PHONY: clean
clean:
	rm -rf $(APPS)
