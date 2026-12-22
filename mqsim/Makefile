CXX ?= g++
CXXFLAGS ?= -O2 -std=c++11
MODULES := src src/exec src/host src/nvm_chip src/nvm_chip/flash_memory src/sim src/ssd src/utils
CPPFLAGS += $(addprefix -I,$(MODULES))
SOURCES := $(foreach dir,$(MODULES),$(wildcard $(dir)/*.cpp))
OBJECTS := $(patsubst src/%.cpp,build/%.o,$(SOURCES))

.PHONY: all clean
all: MQSim

MQSim: $(OBJECTS)
	$(CXX) $(LDFLAGS) $^ $(LDLIBS) -o $@

build/%.o: src/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

-include $(OBJECTS:.o=.d)

clean:
	$(RM) MQSim $(OBJECTS) $(OBJECTS:.o=.d)
