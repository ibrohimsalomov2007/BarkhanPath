# Runs the Barkhan's Pathing core against a simulated robot on your PC.
# Needs g++ and ArduinoJson 7 (set ARDUINOJSON to its src folder, e.g.
#   make run ARDUINOJSON=~/Arduino/libraries/ArduinoJson/src).
ARDUINOJSON ?= $(HOME)/Arduino/libraries/ArduinoJson/src
CORE = ../../src/core/Robot.cpp ../../src/core/Tuning.cpp ../../src/core/Foresight.cpp ../../src/core/L1.cpp \
       ../../src/core/Localizer.cpp ../../src/core/Path.cpp ../../src/core/Protocol.cpp
FLAGS = -std=c++17 -O2 -Wall -Wextra -I$(ARDUINOJSON)

sim_test: sim_test.cpp SimRobot.h $(CORE)
	g++ $(FLAGS) -o $@ sim_test.cpp $(CORE)
run: sim_test
	./sim_test
sim_server: sim_server.cpp SimRobot.h $(CORE)
	g++ $(FLAGS) -pthread -o $@ sim_server.cpp $(CORE)
