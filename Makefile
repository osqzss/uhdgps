# Makefile for uhdgps (Linux)

.PHONY: all clean
all: uhdgps

CC = gcc
CFLAGS += -O3 -Wall -Wextra -std=gnu99 $(shell pkg-config --cflags uhd)
# Write a .d file per object listing the headers it includes, so that
# changing a header rebuilds the objects that use it.
CPPFLAGS += -MMD -MP
#LDLIBS += $(shell pkg-config --libs uhd) -lm -lpthread
UHD_LIBS := $(filter-out -lboost_%,$(shell pkg-config --libs uhd))
LDLIBS   += $(UHD_LIBS) -lm -lpthread

OBJS = uhdgps.o gpssim.o

# Upstream gpssim.c triggers -Wmaybe-uninitialized for 'tmax' with these
# flags. gpssim.c is kept as close to bladeGPS as possible, so the warning
# is silenced for this object only.
gpssim.o: override CFLAGS += -Wno-maybe-uninitialized

uhdgps: $(OBJS)
	$(CC) $(LDFLAGS) $^ $(LDLIBS) -o $@

clean:
	rm -f *.o *.d uhdgps

-include $(OBJS:.o=.d)
