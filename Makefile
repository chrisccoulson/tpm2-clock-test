PKG_CONFIG ?= pkg-config
PKGS = tss2-esys tss2-rc tss2-tctildr

CFLAGS ?= -O2 -g -Wall -Wextra
CFLAGS += $(shell $(PKG_CONFIG) --cflags $(PKGS))
LDLIBS += $(shell $(PKG_CONFIG) --libs $(PKGS)) -lm

BIN = tpm2-clock-rate

prefix ?= /usr/local
bindir ?= $(prefix)/bin

.PHONY: all clean install
all: $(BIN)

$(BIN): tpm2-clock-rate.c
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $< $(LDLIBS)

install: $(BIN)
	install -D -m 755 $(BIN) $(DESTDIR)$(bindir)/$(BIN)

clean:
	rm -f $(BIN)
