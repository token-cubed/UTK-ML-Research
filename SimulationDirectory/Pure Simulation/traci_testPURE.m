
clear all
close all
clc

import traci.constants

% Get the filename of the example scenario
[scenarioPath,~,~] = fileparts(which(mfilename));
% scenarioPath = [scenarioPath '\inter_palmas'];
cd(scenarioPath);

traci.start('sumo-gui -c ./PureSUMOConfig.sumocfg --start');

SIM_STEPS = [1 3600];
beginTime = SIM_STEPS(1);
duration =  SIM_STEPS(2);
endTime =  SIM_STEPS(1) +  SIM_STEPS(2) - 1;

waitingTime = zeros(1, duration);

for i = 1: duration
    traci.simulation.step();
    waitingTime(i) = traci.edge.getUniversal(constants.VAR_WAITING_TIME, 'E0');
end

traci.close();



