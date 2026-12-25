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

clean:
	rm -f $(BIN) out/*.csv out/*.gif

.PHONY: all run demo clean