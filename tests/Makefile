CC        := gcc
CXX       := g++

SRC_DIR   := ../firmware/self_balancing_robot/src
BUILD_DIR := ../build/tests
TARGET    := $(BUILD_DIR)/run_tests

CFLAGS    := -std=c11 -Wall -Wextra -Wpedantic -g -O0 -I$(SRC_DIR)
CXXFLAGS  := -std=c++17 -Wall -Wextra -g -O0 -I$(SRC_DIR)
LDFLAGS   := -lgtest_main -lgtest -pthread -lm

C_SRCS    := $(SRC_DIR)/control/kalman.c $(SRC_DIR)/control/pid.c
CPP_SRCS  := kalman_test.cpp pid_test.cpp

C_OBJS    := $(patsubst $(SRC_DIR)/control/%.c,$(BUILD_DIR)/%.o,$(C_SRCS))
CPP_OBJS  := $(patsubst %.cpp,$(BUILD_DIR)/%.o,$(CPP_SRCS))

.PHONY: all test valgrind clean

all: $(TARGET)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: $(SRC_DIR)/control/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(TARGET): $(C_OBJS) $(CPP_OBJS) | $(BUILD_DIR)
	$(CXX) $(C_OBJS) $(CPP_OBJS) -o $@ $(LDFLAGS)

test: $(TARGET)
	./$(TARGET)

valgrind: $(TARGET)
	valgrind --leak-check=full --show-leak-kinds=all --track-origins=yes --error-exitcode=1 ./$(TARGET)

clean:
	rm -rf $(BUILD_DIR)