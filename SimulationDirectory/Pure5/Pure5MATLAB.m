clear all
close all
clc

import traci.constants

% Get the filename of the example scenario
[scenarioPath,~,~] = fileparts(which(mfilename));
% scenarioPath = [scenarioPath '\inter_palmas'];
cd(scenarioPath);

traci.start('sumo-gui -c ./Pure5SUMOConfig.sumocfg --start');

duration =  57;

vehicleName = 'Zebra';
vehicleName2 = 'CatDog';

position1 = zeros(duration, 2);
position2 = zeros(duration, 2);

for step = 1: duration
    traci.simulation.step();
    vehicle_ids = traci.vehicle.getIDList();
    
    if ismember(vehicleName, vehicle_ids)
        position1(step,:) = traci.vehicle.getPosition(vehicleName);
    else
        position1(step,:) = [NaN, NaN];
    end
    disp(['Step: ', num2str(step), ', Position: ', num2str(position1(step, :))]);
    
    
    if ismember(vehicleName2, vehicle_ids)
        position2(step,:) = traci.vehicle.getPosition(vehicleName2);
    else
        position2(step,:) = [NaN, NaN];
    end
    disp(['Step: ', num2str(step), ', Position: ', num2str(position2(step, :))]);
    
    if sqrt((position2(step,2)-position1(step,2))^2+(position2(step,1)-position1(step,1))^2) < 20
        reason = sscanf(constants.REMOVE_VAPORIZED,'%x');
        traci.sendByteCmd(constants.CMD_SET_VEHICLE_VARIABLE, constants.REMOVE, 'CatDog', reason);
    end
    
    pause(0.5);
end


traci.close();