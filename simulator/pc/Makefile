# P1 meter simulator for a PC (Linux, macOS, WSL)
#   make            build p1sim-pc
#   make test       run the generator test against the reader's parser

CC     ?= cc
CFLAGS ?= -std=c11 -D_DEFAULT_SOURCE -D_DARWIN_C_SOURCE -Wall -Wextra -O2

p1sim-pc: p1sim-pc.c ../main/p1sim.c ../main/p1sim.h
	$(CC) $(CFLAGS) -I../main p1sim-pc.c ../main/p1sim.c -lm -o $@

test_p1sim: ../test/test_p1sim.c ../main/p1sim.c ../../firmware/main/p1parser.c
	$(CC) $(CFLAGS) -I../main -I../../firmware/main $^ -lm -o $@

test: test_p1sim
	./test_p1sim

clean:
	rm -f p1sim-pc test_p1sim

.PHONY: test clean
