# Bilgisayarda birim testleri:  make -C tests
# (Linux, WSL ya da GitHub Actions; gcc yeterli, kart gerekmez)
CORE    := ../Core
CC      ?= gcc
CFLAGS  := -std=gnu11 -O1 -g -Wall -Wextra -fsanitize=undefined -fno-sanitize-recover=undefined \
           -D_GNU_SOURCE= -D__MAIN_H -include stub/main.h -Istub -I$(CORE)/Inc -I.
MODULES := alarm app comm control curve diag fan fsm lcd learn power probe proto supervisor temp
OBJS    := $(MODULES:%=build/%.o) build/sim.o
TESTS   := temp fan control fsm proto lcd app health

all: $(TESTS:%=build/test_%)
	@fail=0; for t in $^; do ./$$t || fail=1; done; \
	 [ $$fail = 0 ] && echo "BUTUN TESTLER GECTI" || { echo "TEST HATASI VAR"; exit 1; }

build/%.o: $(CORE)/Src/%.c $(wildcard $(CORE)/Inc/*.h stub/*.h) | build
	$(CC) $(CFLAGS) -c $< -o $@
build/sim.o: stub/sim.c $(wildcard stub/*.h) | build
	$(CC) $(CFLAGS) -c $< -o $@
build/test_%: test_%.c check.h $(OBJS)
	$(CC) $(CFLAGS) $< $(OBJS) -lm -o $@

# PC aracını kartsız denemek için: build/board yazdığı porttan coolloop.py ile konuşur
board: build/board
build/board: board.c $(OBJS)
	$(CC) $(CFLAGS) $< $(OBJS) -lm -o $@

build:
	mkdir -p build
clean:
	rm -rf build
.PHONY: all board clean
