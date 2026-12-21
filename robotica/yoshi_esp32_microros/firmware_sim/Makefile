# Simulacion en el PC del codigo de yoshi_firmware. No necesita ESP-IDF ni ROS: make && ./sim
FW   := ../yoshi_firmware
SRCS := sim.cpp $(addprefix $(FW)/src/yoshi/,Mission.cpp DriveTrain.cpp Encoder.cpp JumpMechanism.cpp \
        ObstacleDetector.cpp Odometry.cpp AttitudeEstimator.cpp LimitSwitch.cpp Servo.cpp Motor.cpp Led.cpp)
HDRS := $(wildcard stubs/*.h stubs/*/*.h $(FW)/include/yoshi/*.hpp)

sim: $(SRCS) $(HDRS)
	$(CXX) -std=c++17 -O1 -Wall -Wextra -Wno-unused-parameter -Wno-missing-field-initializers \
	    -I stubs -I $(FW)/include $(SRCS) -o $@

run: sim
	./sim

clean:
	rm -f sim
.PHONY: run clean
