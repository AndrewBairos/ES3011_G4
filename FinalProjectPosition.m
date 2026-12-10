clr;
clear;
close all;
import SimpleSmartMotor_h;
import smc_header_h;

motor = SimpleSmartMotor_h.SimpleSmartMotor();
isConnected = motor.begin();

if (~isConnected)
    error('Failed to connect to the motor.');
end
    
motor.write_rpm(1)