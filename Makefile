CC ?= clang
CFLAGS ?= -O3 -Wall -Wextra -std=c99 -I./xc/include -I./sim/include
LDFLAGS ?= -lm
XC_FLAG = -x c

SIM_SRCS = sim/src/xc_runtime.c sim/src/gimbal_physics.c sim/src/sensor_models.c sim/src/scenario_runner.c
SIM_BIN = bin/gimbal_sim

TEST_BINS = \
	bin/test_fixed_math \
	bin/test_vector_matrix \
	bin/test_quaternion \
	bin/test_foc \
	bin/test_biquad \
	bin/test_ekf \
	bin/test_closed_loop \
	bin/test_edge_cases \
	bin/test_fdir_bench \
	bin/test_runner

.PHONY: all test test-sanitize check-xc sim lint bench clean

all: $(SIM_BIN) $(TEST_BINS)

bin:
	mkdir -p bin

$(SIM_BIN): sim/main_sim.c $(SIM_SRCS) | bin
	$(CC) $(CFLAGS) $< $(SIM_SRCS) -o $@ $(LDFLAGS)

bin/test_fixed_math: tests/unit/test_fixed_math.c | bin
	$(CC) $(CFLAGS) $< $(XC_FLAG) xc/core/fixed_math.xc -o $@ $(LDFLAGS)

bin/test_vector_matrix: tests/unit/test_vector_matrix.c | bin
	$(CC) $(CFLAGS) $< $(XC_FLAG) xc/core/fixed_math.xc xc/core/vector3.xc xc/core/matrix3x3.xc -o $@ $(LDFLAGS)

bin/test_quaternion: tests/unit/test_quaternion.c | bin
	$(CC) $(CFLAGS) $< $(XC_FLAG) xc/core/fixed_math.xc xc/core/vector3.xc xc/core/matrix3x3.xc xc/core/quaternion.xc -o $@ $(LDFLAGS)

bin/test_foc: tests/unit/test_foc.c | bin
	$(CC) $(CFLAGS) $< $(XC_FLAG) xc/core/fixed_math.xc xc/foc/clarke_park.xc xc/foc/svpwm.xc xc/foc/current_loop.xc -o $@ $(LDFLAGS)

bin/test_biquad: tests/unit/test_biquad.c | bin
	$(CC) $(CFLAGS) $< $(XC_FLAG) xc/core/fixed_math.xc xc/sensors/biquad_filter.xc xc/sensors/notch_bank.xc -o $@ $(LDFLAGS)

bin/test_ekf: tests/unit/test_ekf.c | bin
	$(CC) $(CFLAGS) $< $(XC_FLAG) xc/core/fixed_math.xc xc/core/vector3.xc xc/core/matrix3x3.xc xc/core/quaternion.xc xc/estimation/es_ekf.xc xc/estimation/ekf_covariance.xc -o $@ $(LDFLAGS)

bin/test_closed_loop: tests/integration/test_closed_loop.c $(SIM_SRCS) | bin
	$(CC) $(CFLAGS) $^ -o $@ $(LDFLAGS)

bin/test_edge_cases: tests/regression/test_edge_cases.c | bin
	$(CC) $(CFLAGS) $< $(XC_FLAG) xc/core/fixed_math.xc xc/core/vector3.xc xc/core/matrix3x3.xc xc/core/quaternion.xc xc/kinematics/gimbal_kinematics.xc xc/fdir/limit_checker.xc xc/fdir/health_monitor.xc -o $@ $(LDFLAGS)

bin/test_fdir_bench: tests/unit/test_fdir_bench.c | bin
	$(CC) $(CFLAGS) $< $(XC_FLAG) xc/tests/test_fdir_bench.xc xc/fdir/*.xc xc/core/fixed_math.xc -o $@ $(LDFLAGS)

# Compile every XC module as C so a missing include or declaration in a module
# that no test links (sensors, missions, system tiles) still fails the build.
XC_SRCS = $(wildcard xc/*/*.xc)

check-xc:
	@for f in $(XC_SRCS); do $(CC) $(CFLAGS) -Werror=implicit-function-declaration -fsyntax-only $(XC_FLAG) $$f || exit 1; done
	@echo "All $(words $(XC_SRCS)) XC modules compile."

bin/test_runner: tests/test_runner.c | bin
	$(CC) $(CFLAGS) $< -o $@

test: check-xc $(TEST_BINS)
	@echo "Executing Unit and Integration Test Suites..."
	@./bin/test_fixed_math
	@./bin/test_vector_matrix
	@./bin/test_quaternion
	@./bin/test_foc
	@./bin/test_biquad
	@./bin/test_ekf
	@./bin/test_closed_loop
	@./bin/test_edge_cases
	@./bin/test_fdir_bench
	@echo "All 9 verification suites passed with zero failures."

# Rebuild and run every suite under UBSan and ASan, so undefined behaviour
# (negative shifts, signed overflow, bad float-to-int casts) fails the run
# instead of happening to work at -O3. Cleans before and after so the
# instrumented binaries never stand in for the normal ones.
SAN_FLAGS = -O1 -g -fno-omit-frame-pointer -fsanitize=undefined,address -fno-sanitize-recover=undefined

test-sanitize:
	@$(MAKE) --no-print-directory clean >/dev/null
	@$(MAKE) --no-print-directory test CC=clang CFLAGS="$(SAN_FLAGS) -Wall -Wextra -std=c99 -I./xc/include -I./sim/include" LDFLAGS="-lm $(SAN_FLAGS)"; \
	status=$$?; $(MAKE) --no-print-directory clean >/dev/null; exit $$status

sim: $(SIM_BIN)
	@./$(SIM_BIN)

lint:
	@python3 scripts/check_no_em_dashes.py

bench:
	@python3 tools/generate_benchmarks.py

clean:
	rm -rf bin build *.o
