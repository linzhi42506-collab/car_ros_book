CXX      ?= g++
CXXFLAGS ?= -O2 -std=c++17 -Wall -Wextra -Iinclude -I/usr/include/eigen3

all: test_core

test_core: src/test_core.cpp include/core_skeleton.hpp
	$(CXX) $(CXXFLAGS) src/test_core.cpp -o $@

test_failure: src/test_failure.cpp include/core_skeleton.hpp
	$(CXX) $(CXXFLAGS) src/test_failure.cpp -o $@

clean:
	rm -f test_core test_failure

.PHONY: all clean
