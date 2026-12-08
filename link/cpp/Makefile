# link_tool: slamrs_link.hpp checked without a rig. `make test` runs its selftest.
CXX      ?= g++
CXXFLAGS ?= -O2 -std=c++14 -Wall -Wextra -Wpedantic -Wconversion -Wshadow
BUILD    ?= build

$(BUILD)/link_tool: link_tool.cpp slamrs_link.hpp
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) -o $@ link_tool.cpp -pthread

test: $(BUILD)/link_tool
	$(BUILD)/link_tool selftest

clean:
	rm -rf $(BUILD)

.PHONY: test clean
