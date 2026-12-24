CXX ?= c++
CXXFLAGS ?= -O3
CXXFLAGS += -std=c++17 -Wall -Wextra -Wpedantic

PHYSICS = build/physics/contacts.o
VEHICLES = $(PHYSICS) build/robots/vehicles.o
SCENE = $(VEHICLES) build/demo/scene.o build/demo/render.o
DEMO = $(SCENE) build/demo/window.o build/demo/main.o
TESTS = build/tests/contacts build/tests/vehicles build/tests/scene build/tests/faults

.PHONY: all run faults test bench clean
all: playpen

playpen: $(DEMO)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ -o $@

build/%.o: %.cpp
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

run: playpen
	./playpen

faults: playpen
	./playpen --faults --once

test: $(TESTS)
	@for t in $^; do ./$$t || exit 1; done

build/tests/contacts: build/tests/contacts.o $(PHYSICS)
build/tests/vehicles: build/tests/vehicles.o $(VEHICLES)
build/tests/scene: build/tests/scene.o $(SCENE)
build/tests/faults: build/tests/faults.o $(VEHICLES) build/demo/scene.o
$(TESTS):
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ -o $@

bench: playpen
	./playpen --headless 100

clean:
	rm -rf build playpen

-include $(DEMO:.o=.d) $(TESTS:=.d)
