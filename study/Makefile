CXX      := g++
CXXFLAGS := -std=c++17 -Wall -Wextra -Wpedantic -g -fsanitize=address,undefined
BIN      := bin

.PHONY: all 01 01b 02 03 04 05 run01 run01b run02 run03 run04 run05 clean

all: $(BIN)/01_swap $(BIN)/01b_pointer_ref $(BIN)/02_array_stats $(BIN)/03_string $(BIN)/04_struct_point $(BIN)/05_pointer

01: $(BIN)/01_swap
01b: $(BIN)/01b_pointer_ref
02: $(BIN)/02_array_stats
03: $(BIN)/03_string
04: $(BIN)/04_struct_point
05: $(BIN)/05_pointer

$(BIN)/%: exercises/%.cpp | $(BIN)
	$(CXX) $(CXXFLAGS) $< -o $@

$(BIN):
	mkdir -p $(BIN)

run01: 01
	./$(BIN)/01_swap

run01b: 01b
	./$(BIN)/01b_pointer_ref

run02: 02
	./$(BIN)/02_array_stats

run03: 03
	./$(BIN)/03_string

run04: 04
	./$(BIN)/04_struct_point

run05: 05
	./$(BIN)/05_pointer

clean:
	rm -rf $(BIN)