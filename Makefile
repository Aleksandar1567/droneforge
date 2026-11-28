CC      ?= gcc
CFLAGS  ?= -std=c11 -O2 -g -Wall -Wextra -Wpedantic -Wshadow
LDLIBS  = -lm

SRC   = $(wildcard src/*.c)
LIB   = $(filter-out src/main.c,$(SRC))
OBJ   = $(LIB:src/%.c=build/%.o)
TESTS = $(patsubst tests/%.c,build/%,$(wildcard tests/test_*.c))

all: build/droneforge

build:
	mkdir -p build

build/%.o: src/%.c $(wildcard src/*.h) | build
	$(CC) $(CFLAGS) -Isrc -c $< -o $@

build/droneforge: src/main.c $(OBJ)
	$(CC) $(CFLAGS) -Isrc $^ -o $@ $(LDLIBS)

build/test_%: tests/test_%.c tests/minitest.h $(OBJ) | build
	$(CC) $(CFLAGS) -Isrc -Itests $< $(OBJ) -o $@ $(LDLIBS)

test: $(TESTS)
	@set -e; for t in $(TESTS); do echo "== $$t"; ./$$t; done; echo "ALL TESTS PASSED"

# run everything with AddressSanitizer + UBSan
asan:
	$(MAKE) clean
	$(MAKE) test CFLAGS="-std=c11 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-omit-frame-pointer"

run: build/droneforge
	./build/droneforge > flight.csv
	@echo "wrote flight.csv  (python3 tools/plot.py flight.csv)"

clean:
	rm -rf build flight.csv

.PHONY: all test asan run clean
