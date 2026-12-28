CXX ?= c++
FLAGS = -std=c++17 -O3 -Wall
SRC = $(wildcard Core/*.cpp)
test: build/sim_test
	./build/sim_test
build/sim_test: $(SRC) Core/*.h tests/sim_test.cpp
	@mkdir -p build
	$(CXX) $(FLAGS) $(SRC) tests/sim_test.cpp -o $@
