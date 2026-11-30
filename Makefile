UNAME_S := $(shell uname -s)
XEZIM_BIN ?= $(shell which xezim 2>/dev/null || echo /Users/jasonjacobs/work/tools/xezim/bin/xezim)
XEZIM_ROOT ?= $(shell dirname $$(dirname $(XEZIM_BIN)))
XEZIM_INC ?= $(XEZIM_ROOT)/include

CC ?= cc
CFLAGS = -O2 -Wall -Wextra -fPIC -I$(XEZIM_INC)

ifeq ($(UNAME_S),Darwin)
  VPI_LIB = vpi/ams_vpi.dylib
  LDFLAGS = -shared -undefined dynamic_lookup
else
  VPI_LIB = vpi/ams_vpi.so
  LDFLAGS = -shared
endif

.PHONY: all demo clean

all: $(VPI_LIB)

$(VPI_LIB): vpi/ams_vpi.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $<

demo: $(VPI_LIB)
	python3 run_demo.py

clean:
	rm -f vpi/ams_vpi.dylib vpi/ams_vpi.so demo/idac_waves.csv
