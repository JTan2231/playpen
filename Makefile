CXX ?= c++
CXXFLAGS ?= -O3
CXXFLAGS += -std=c++17 -Wall -Wextra -Wpedantic

PHYSICS = build/physics/contacts.o
VEHICLES = $(PHYSICS) build/robots/vehicles.o
SENSORS = build/robots/camera.o build/robots/sensors.o
SCAN = build/network/wifi.o build/robots/discovery.o build/robots/search.o build/robots/mapping.o \
       build/robots/features.o build/robots/vio.o build/robots/tracking.o \
       build/robots/reconstruction.o build/robots/network.o
ROBOTS = $(VEHICLES) $(SENSORS) $(SCAN) build/robots/navigation.o build/robots/control.o build/robots/robot.o
MAPS = build/demo/indoor.o build/demo/maps.o build/demo/apartment.o
SCENE = $(ROBOTS) $(MAPS) build/demo/routes.o build/demo/setup.o build/demo/scene.o
RENDER = build/demo/viewer.o build/demo/render.o
DEMO = $(SCENE) $(RENDER) build/demo/window.o build/demo/main.o

ifeq ($(shell uname -s),Darwin)
DEMO += build/demo/window_macos.o
LDLIBS += -framework AppKit -framework CoreGraphics
endif

.PHONY: all run faults sensors room apartment bench clean
all: playpen

playpen: $(DEMO)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

build/%.o: %.cpp
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

build/%.o: %.mm
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -fobjc-arc -MMD -MP -c $< -o $@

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

bench: playpen
	./playpen --headless 100

clean:
	rm -rf build playpen

-include $(DEMO:.o=.d)
