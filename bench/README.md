# Host-side motor regression

Compile step.cpp as C++17 with assertions enabled. It writes telemetry.csv in the working directory. No board or middleware is required and no command is sent to a device.

The Motor interface accepts target RPM and signed encoder counts. Sim is a first-order synthetic response with a 120 ms time constant. The model uses 1,055 ticks per revolution and a 1,000 ms timeout from arduino_code_1.cpp. The host guard rejects non-finite inputs, simulated requests above 120 RPM and cycles above 100 ms. These are test settings. The original firmware has not been changed or validated.

The 60 RPM test varies the cycle between 17 and 23 ms and crosses a 32-bit clock wrap. The telemetry includes target, estimate, signed error and watchdog state. Mean signed error over 1.1–1.8 seconds was about 0.03 RPM in this simulation.

For traceability the source declares left direction pins 26/27, enable 25 and encoder 18/21. Right direction pins are 33/32, enable 5 and encoder 23/15. These are declarations from the existing source. Electrical compatibility, encoder polarity, actuator limits and the firmware's velocity scaling remain unverified. No hardware adapter, ROS integration test or physical step response is claimed.
