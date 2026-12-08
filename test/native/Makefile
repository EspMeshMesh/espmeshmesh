# Host unit tests for pure protocol helpers (no Arduino/IDF needed).
CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -DESPHOME_LOG_LEVEL=0 -Isrc

.PHONY: test clean
test: serialframes_test
	./serialframes_test

serialframes_test: ../../src/serialframes.cpp ../../src/meshaddress.cpp test_serialframes.cpp
	$(CXX) $(CXXFLAGS) -I../../src -o $@ $^

clean:
	rm -f serialframes_test
