CC      ?= cc
CFLAGS  += -O2 -Wall -Wextra -std=c11 -I../config -I../core
LDLIBS  += -lm

CORE_SRC = ../core/fft.c ../core/xcorr.c ../core/filters.c \
           ../core/ringbuf.c ../core/velocity.c ../core/recon.c \
           ../core/fusion.c

.PHONY: test clean

test: test_xcorr
	./test_xcorr

test_xcorr: test_xcorr.c $(CORE_SRC)
	$(CC) $(CFLAGS) $^ -o $@ $(LDLIBS)

clean:
	rm -f test_xcorr
