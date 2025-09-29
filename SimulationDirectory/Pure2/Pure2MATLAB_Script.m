
clear all
close all
clc

import traci.constants

% Get the filename of the example scenario
[scenarioPath,~,~] = fileparts(which(mfilename));
% scenarioPath = [scenarioPath '\inter_palmas'];
cd(scenarioPath);

traci.start('sumo-gui -c ./Pure2SUMOConfig.sumocfg --start');

SIM_STEPS = [1 250];
beginTime = SIM_STEPS(1);
duration =  SIM_STEPS(2);
endTime =  SIM_STEPS(1) +  SIM_STEPS(2) - 1;

position = zeros(1, duration);

for step = 1: duration
    traci.simulation.step();
    vehicle_ids = traci.vehicle.getIDList();
    
    if ~isempty(vehicle_ids)
        for i = 1:length(vehicle_ids)
        vehicle_id = vehicle_ids{i};
        position = traci.vehicle.getPosition(vehicle_id);
        position(step) = position(1);
        end
    end
end


traci.close();

