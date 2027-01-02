CXX ?= c++
CXXFLAGS ?= -O3
CXXFLAGS += -std=c++17 -Wall -Wextra -Wpedantic

SENSORS = build/robots/camera.o build/robots/sensors.o
SCAN = build/network/wifi.o build/robots/discovery.o build/robots/search.o build/robots/mapping.o \
       build/robots/features.o build/robots/vio.o build/robots/tracking.o \
       build/robots/reconstruction.o build/robots/network.o
DRONE = build/robots/vehicles.o $(SENSORS) $(SCAN) build/robots/navigation.o build/robots/control.o build/robots/robot.o
APARTMENT = build/environments/indoor.o build/environments/apartment.o \
            build/environments/apartment_paint.o build/environments/apartment_clutter.o
SIMULATION = build/physics/contacts.o $(DRONE) $(APARTMENT) build/simulation/scene.o
GRAPHICS = build/graphics/viewer.o build/graphics/window.o
DEMO = $(SIMULATION) $(GRAPHICS) build/demo/render.o build/demo/main.o

ifeq ($(shell uname -s),Darwin)
GRAPHICS += build/graphics/window_macos.o
LDLIBS += -framework AppKit -framework CoreGraphics
endif

.PHONY: all run apartment hotel bench clean
all: playpen

playpen: $(DEMO)
	$(CXX) $(CXXFLAGS) $(LDFLAGS) $^ $(LDLIBS) -o $@

build/environments/apartment.o: CPPFLAGS += -DPLAYPEN_ROOT='"$(CURDIR)"'

build/%.o: %.cpp
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

build/%.o: %.mm
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -fobjc-arc -MMD -MP -c $< -o $@

run: playpen
	./playpen

apartment hotel: playpen
	./playpen --scenario $@ --once

RUNS ?= 1
bench: playpen
	./playpen --headless $(RUNS)

clean:
	rm -rf build playpen

-include $(DEMO:.o=.d)

# Standalone city viewer. The map contains no robot or simulation state.
LA_MAP = build/tools/la_map.o build/environments/city.o $(filter-out build/graphics/viewer.o,$(GRAPHICS))

.PHONY: la-map
la-map: build/la-map
	./build/la-map

build/la-map: $(LA_MAP) | build/la/city.bin
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) -o $@

build/la/city.bin: scenes/la/city.bin.gz
	@mkdir -p $(@D)
	gzip -dc $< > $@.tmp && mv $@.tmp $@

-include $(LA_MAP:.o=.d)

# Standalone SLAM-Former. The demo never links this library.
SF_DATA = slamformer/data
SF_URL = https://huggingface.co/Jarrome/SLAM-Former/resolve/0af12207dc1e79fc4d3fd2a191aa72085cabeda9/224/V1.1-long.pth
SF_SHA = 5375d5cfdf2423327d71bbd38351f1219a66c68e0a1fce34ee63b058d28ccfd1

.PHONY: slamformer slamformer-weights capture-apartment bench-slamformer apartment-map
slamformer: build/libslamformer.a slamformer-weights

ifeq ($(shell uname -s),Darwin)
SF_MODEL = build/slamformer/model.o
SF_LIBS = -framework Metal -lobjc

build/slamformer/kernels.metallib: slamformer/kernels.metal slamformer/attention.metal slamformer/conv.metal
	@mkdir -p $(@D)
	xcrun metal -std=metal3.1 -O3 -c $< -o $(@D)/kernels.air
	xcrun metallib $(@D)/kernels.air -o $@

build/slamformer/model.o: build/slamformer/kernels.metallib
else
SF_MODEL = build/slamformer/cpu.o
SF_LIBS = -pthread

$(SF_MODEL): CXXFLAGS += -march=native -pthread -fno-math-errno

build/tools/map_slamformer.o: tools/map_slamformer.mm
	@mkdir -p $(@D)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -x c++ -MMD -MP -c $< -o $@
endif

build/libslamformer.a: $(SF_MODEL)
	$(AR) rcs $@ $^

build/slamformer/pack: build/slamformer/pack.o
	$(CXX) $(LDFLAGS) $^ -o $@

slamformer-weights: $(SF_DATA)/weights.bin

# Pack once. Do not fetch the original again on clean builds.
$(SF_DATA)/weights.bin: | build/slamformer/pack
	@mkdir -p $(@D)
	curl -fL --retry 3 -C - -o $(@D)/V1.1-long.pth $(SF_URL)
	echo "$(SF_SHA)  $(@D)/V1.1-long.pth" | shasum -a 256 -c -
	build/slamformer/pack $(@D)/V1.1-long.pth $@.tmp
	mv $@.tmp $@
	rm $(@D)/V1.1-long.pth

build/capture-apartment: $(SIMULATION) build/tools/capture_apartment.o
	$(CXX) $(LDFLAGS) $^ -o $@

capture-apartment: build/capture-apartment
	@mkdir -p $(SF_DATA)
	$< $(SF_DATA)/apartment.rgb $${TRASH:+--trash "$$TRASH"}

build/bench-slamformer: build/tools/bench_slamformer.o build/libslamformer.a
	$(CXX) $(LDFLAGS) $^ $(SF_LIBS) -o $@

$(SF_DATA)/apartment.rgb:
	$(MAKE) capture-apartment

bench-slamformer: build/bench-slamformer slamformer-weights $(SF_DATA)/apartment.rgb
	$< $(SF_DATA)/weights.bin $(SF_DATA)/apartment.rgb

build/map-slamformer: build/tools/map_slamformer.o $(GRAPHICS) build/libslamformer.a
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) $(SF_LIBS) -o $@

# make apartment-map [TRASH=0-100] [SAVE=directory [HEADLESS=1]]
apartment-map: build/capture-apartment build/map-slamformer slamformer-weights
	@set -e; \
	if [ -n "$$SAVE" ]; then \
		mkdir -p "$$SAVE"; stream="$$SAVE/apartment.rgb"; \
		set -- --save "$$SAVE"; \
		if [ "$$HEADLESS" = 1 ]; then set -- "$$@" --no-view; fi; \
	elif [ "$$HEADLESS" = 1 ]; then \
		echo "HEADLESS=1 requires a destination, e.g. SAVE=build/map" >&2; exit 1; \
	else \
		stream=$$(mktemp "$${TMPDIR:-/tmp}/apartment.XXXXXXXX"); \
		trap 'unlink "$$stream"' EXIT; \
	fi; \
	echo "Recording guided apartment survey (trash $${TRASH:-scene defaults})..."; \
	build/capture-apartment "$$stream" --full $${TRASH:+--trash "$$TRASH"}; \
	build/map-slamformer $(SF_DATA)/weights.bin "$$stream" "$$@"

-include $(SF_MODEL:.o=.d) build/slamformer/pack.d build/tools/capture_apartment.d \
         build/tools/bench_slamformer.d build/tools/map_slamformer.d
