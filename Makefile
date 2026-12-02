CC      ?= gcc
CFLAGS  ?= -std=c11 -O2 -g -Wall -Wextra -Wpedantic -Wshadow
LDLIBS  = -lm
BUILD   ?= build

SRC   = $(wildcard src/*.c)
LIB   = $(filter-out src/main.c,$(SRC))
OBJ   = $(LIB:src/%.c=$(BUILD)/%.o)
TESTS = $(patsubst tests/%.c,$(BUILD)/%,$(wildcard tests/test_*.c))

all: $(BUILD)/droneforge

$(BUILD):
	mkdir -p $@

$(BUILD)/%.o: src/%.c $(wildcard src/*.h) | $(BUILD)
	$(CC) $(CFLAGS) -Isrc -c $< -o $@

$(BUILD)/droneforge: src/main.c $(OBJ)
	$(CC) $(CFLAGS) -Isrc $^ -o $@ $(LDLIBS)

$(BUILD)/test_%: tests/test_%.c tests/minitest.h $(OBJ) | $(BUILD)
	$(CC) $(CFLAGS) -Isrc -Itests $< $(OBJ) -o $@ $(LDLIBS)

test: $(TESTS)
	@set -e; for t in $(TESTS); do echo "== $$t"; ./$$t; done; echo "ALL TESTS PASSED"

# run everything with AddressSanitizer + UBSan, in its own build directory so the
# instrumented objects never get mixed into the normal build
asan:
	$(MAKE) test BUILD=build/asan CFLAGS="-std=c11 -O1 -g -Wall -Wextra -fsanitize=address,undefined -fno-omit-frame-pointer"

run: $(BUILD)/droneforge
	./$(BUILD)/droneforge > flight.csv
	@echo "wrote flight.csv  (python3 tools/plot.py flight.csv)"

# ---- 3D viewer: raylib is downloaded and built into third_party/ the first time ----
RAYLIB_VERSION = 5.5
RAYLIB_DIR     = third_party/raylib-$(RAYLIB_VERSION)
RAYLIB_LIB     = $(RAYLIB_DIR)/src/libraylib.a
VIEWER_LDLIBS  = -lGL -lm -lpthread -ldl -lrt -lX11

$(RAYLIB_LIB):
	mkdir -p third_party
	curl -fsSL https://github.com/raysan5/raylib/archive/refs/tags/$(RAYLIB_VERSION).tar.gz | tar -xz -C third_party
	MAKEFLAGS= $(MAKE) -C $(RAYLIB_DIR)/src PLATFORM=PLATFORM_DESKTOP -j4

$(BUILD)/viewer: viewer/viewer.c $(OBJ) $(RAYLIB_LIB) | $(BUILD)
	$(CC) $(CFLAGS) -Isrc -isystem $(RAYLIB_DIR)/src $< $(OBJ) $(RAYLIB_LIB) -o $@ $(VIEWER_LDLIBS)

viewer: $(BUILD)/viewer

fly: $(BUILD)/viewer
	./$(BUILD)/viewer

clean:
	rm -rf build flight.csv

# also removes the downloaded raylib
distclean: clean
	rm -rf third_party

.PHONY: all test asan run viewer fly clean distclean
