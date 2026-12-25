CXX ?= c++
CXXFLAGS ?= -O3
CXXFLAGS += -std=c++17 -Wall -Wextra -Wpedantic

PHYSICS = build/physics/contacts.o
VEHICLES = $(PHYSICS) build/robots/vehicles.o
SENSORS = build/robots/camera.o build/robots/sensors.o
SCAN = build/network/wifi.o build/robots/discovery.o build/robots/reconstruction.o build/robots/network.o
ROBOTS = $(VEHICLES) $(SENSORS) $(SCAN) build/robots/navigation.o build/robots/control.o build/robots/robot.o
MAPS = build/demo/indoor.o build/demo/maps.o build/demo/apartment.o
SCENE = $(ROBOTS) $(MAPS) build/demo/routes.o build/demo/setup.o build/demo/scene.o
DEMO = $(SCENE) build/demo/viewer.o build/demo/render.o build/demo/window.o build/demo/main.o
TESTS = build/tests/contacts build/tests/vehicles build/tests/streams build/tests/camera \
        build/tests/robot_sensors build/tests/robots build/tests/scene build/tests/faults build/tests/sensors \
        build/tests/network build/tests/room build/tests/apartment build/tests/splat \
        build/tests/completeness build/tests/discovery build/tests/indoor build/tests/navigation build/tests/return

.PHONY: all run faults sensors room apartment test bench clean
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

apartment: playpen
	./playpen --scenario apartment --once

test: $(TESTS)
	@for t in $^; do ./$$t || exit 1; done

build/tests/contacts: build/tests/contacts.o $(PHYSICS)
build/tests/vehicles: build/tests/vehicles.o $(VEHICLES)
build/tests/streams: build/tests/streams.o
build/tests/camera: build/tests/camera.o build/robots/camera.o
build/tests/robot_sensors: build/tests/robot_sensors.o $(SENSORS)
build/tests/robots: build/tests/robots.o $(ROBOTS)
build/tests/scene: build/tests/scene.o $(SCENE) build/demo/render.o
build/tests/network: build/tests/network.o $(ROBOTS)
build/tests/indoor: build/tests/indoor.o build/demo/indoor.o
build/tests/navigation: build/tests/navigation.o $(MAPS) build/robots/camera.o build/robots/discovery.o build/robots/navigation.o
build/tests/return: build/tests/return.o $(SCENE)
build/tests/room: build/tests/room.o $(SCENE) build/demo/render.o build/tests/ground_truth.o
build/tests/apartment: build/tests/apartment.o $(SCENE) build/demo/render.o
build/tests/splat: build/tests/splat.o build/demo/viewer.o $(ROBOTS)
build/tests/discovery: build/tests/discovery.o build/robots/discovery.o build/robots/navigation.o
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
