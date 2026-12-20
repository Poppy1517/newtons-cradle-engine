CXX      ?= c++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -pedantic
TARGET   := newton_cradle
TEST_BIN := newton_cradle_tests
OUT_DIR  := ../../outputs
DOCS_OUT := ../../docs/index.html

.PHONY: all run test clean

all: $(TARGET)

$(TARGET): main.cpp cradle.hpp
	$(CXX) $(CXXFLAGS) main.cpp -o $(TARGET)

$(TEST_BIN): tests.cpp cradle.hpp
	$(CXX) $(CXXFLAGS) tests.cpp -o $(TEST_BIN)

run: $(TARGET)
	mkdir -p $(OUT_DIR) ../../docs
	./$(TARGET) --out-dir $(OUT_DIR) --docs-html $(DOCS_OUT)

test: $(TEST_BIN)
	./$(TEST_BIN)

clean:
	rm -f $(TARGET) $(TEST_BIN)
