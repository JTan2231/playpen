CXX ?= c++
CXXFLAGS ?= -O3
CXXFLAGS += -std=c++17 -Wall -Wextra -Wpedantic

PHYSICS = build/physics/contacts.o
VEHICLES = $(PHYSICS) build/robots/vehicles.o
SCENE = $(VEHICLES) build/robots/camera.o build/demo/control.o build/demo/indoor.o build/demo/navigation.o build/demo/scene.o
SCAN = build/demo/discovery.o build/demo/reconstruction.o build/demo/network.o
DEMO = $(SCENE) $(SCAN) build/demo/viewer.o build/demo/render.o build/demo/window.o build/demo/main.o
TESTS = build/tests/contacts build/tests/vehicles build/tests/streams build/tests/camera \
        build/tests/scene build/tests/faults build/tests/sensors build/tests/network build/tests/room build/tests/splat \
        build/tests/completeness build/tests/discovery build/tests/indoor build/tests/lidar build/tests/navigation build/tests/return

.PHONY: all run faults sensors room test bench clean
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

sensors: playpen
	./playpen --sensors --once

room: playpen
	./playpen --scenario room --once

test: $(TESTS)
	@for t in $^; do ./$$t || exit 1; done

build/tests/contacts: build/tests/contacts.o $(PHYSICS)
build/tests/vehicles: build/tests/vehicles.o $(VEHICLES)
build/tests/streams: build/tests/streams.o
build/tests/camera: build/tests/camera.o build/robots/camera.o
build/tests/scene: build/tests/scene.o $(SCENE) build/demo/render.o
build/tests/network: build/tests/network.o $(SCAN) $(SCENE)
build/tests/indoor: build/tests/indoor.o build/demo/indoor.o
build/tests/lidar: build/tests/lidar.o
build/tests/navigation: build/tests/navigation.o build/demo/navigation.o build/demo/discovery.o build/demo/indoor.o
build/tests/return: build/tests/return.o $(SCENE)
build/tests/room: build/tests/room.o $(SCENE) build/demo/render.o $(SCAN) build/tests/ground_truth.o
build/tests/splat: build/tests/splat.o build/demo/viewer.o $(SCAN) $(SCENE)
build/tests/discovery: build/tests/discovery.o build/demo/discovery.o build/demo/navigation.o
build/tests/completeness: build/tests/completeness.o build/tests/ground_truth.o
build/tests/faults: build/tests/faults.o $(SCENE)
build/tests/sensors: build/tests/sensors.o $(SCENE)
$(TESTS):
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ -o $@

bench: playpen
	./playpen --headless 100

clean:
	rm -rf build playpen

-include build/tests/ground_truth.d $(DEMO:.o=.d) $(TESTS:=.d)
