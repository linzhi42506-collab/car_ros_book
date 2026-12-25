CXX      ?= g++
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Iinclude -I/usr/include/eigen3
BIN      := arm_plan

all: $(BIN)

$(BIN): src/main.cpp $(wildcard include/*.hpp)
	$(CXX) $(CXXFLAGS) src/main.cpp -o $(BIN)

run: $(BIN)
	./$(BIN) --target 0.40 0.00 0.05

demo: $(BIN)
	./$(BIN) --demo 300

check: out/check_planner
	./out/check_planner

out/check_planner: tests/check_planner.cpp $(wildcard include/*.hpp)
	mkdir -p out
	$(CXX) $(CXXFLAGS) $< -o $@

clean:
	rm -f $(BIN) out/check_planner out/*.csv out/*.gif

.PHONY: all run demo check clean
