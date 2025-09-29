clear all 
close all 
clc

import traci.constants
main_loop = 0;
randomSeed = 1;
while main_loop < 3
    
    escapeFlag = false;
    [scenarioPath,~,~] = fileparts(which(mfilename));
    cd(scenarioPath);
    
    config_file = 'ReplicaSUMOConfig.sumocfg'; % Replace with your actual config file
    command = ['sumo --seed ', randomSeed, ' -c ', config_file];
    % Run the SUMO simulation
    status = system(command);
    

    traci.start('sumo-gui -c ./ReplicaSUMOConfig.sumocfg --start --quit-on-end');

    Ego_Position = zeros(1500, 2);
    EV_Position = zeros(1500, 2);
    EV_proximity_idx = zeros(1500,1);
    Vehicle_Positions = struct();
    Awareness_Sphere_Large = struct();
    EV_NEARBY = false;
    duration = 1100; 

    for k = 1:400
        traci.simulation.step();
    %     pause(0.05);
    end
    traci.simulation.step();
    vehicle_names = traci.vehicle.getIDList();
    vehicle_names = vehicle_names';
    % pause(0.05);
    
    step = 402;
    while step <= duration & escapeFlag == false
	
        traci.simulation.step();
        vehicles_in_simulation = traci.vehicle.getIDList();
    
        if ~isempty(vehicles_in_simulation)
            
            if ismember('EV', vehicles_in_simulation)
            EV_Position((step),:) = traci.vehicle.getPosition(vehicle_names{strcmp(vehicle_names, 'EV')}); 
            end

            if ismember('Ego', vehicles_in_simulation)
            Ego_Position((step),:) = traci.vehicle.getPosition(vehicle_names{strcmp(vehicle_names, 'Ego')}); 
            end
       
            [current_vehicles, idx_present] = ismember(vehicles_in_simulation, vehicle_names);
            current_vehicle_names = vehicles_in_simulation(current_vehicles);
            removeidx = strcmp(current_vehicle_names, 'Ego') | strcmp(current_vehicle_names, 'EV');
            current_vehicle_names(removeidx) = [];

            step_positions = []; 
            for i = 1:length(current_vehicle_names)
                vehicle_name = current_vehicle_names{i};
                position = traci.vehicle.getPosition(vehicle_name);
                step_positions = [step_positions; position];
            end
       
            Vehicle_Positions(step).names = current_vehicle_names;
            Vehicle_Positions(step).positions = step_positions;

            step_positions = []; %might be worth keeping then deleting the ones that fulfill if statement later 
            sphere_of_names = [];
       
       
            for i = 1:length(current_vehicle_names)
                if Ego_Position(step,1) ~= 0
                    if sqrt((Ego_Position(step,1) - Vehicle_Positions(step).positions(i,1))^2 ...
                    + (Ego_Position(step,2) - Vehicle_Positions(step).positions(i,2))^2) <= 50
                    vehicle_name = current_vehicle_names{i};
                    position = traci.vehicle.getPosition(vehicle_name);
                    step_positions = [step_positions; position];  
                    sphere_of_names = [sphere_of_names; vehicle_name];     
                    end
       
                    Awareness_Sphere_Large(step).positions = step_positions;
                    Awareness_Sphere_Large(step).names = sphere_of_names;
       
                    if sqrt((Ego_Position(step,1) - EV_Position(step,1))^2 ...
                    + (Ego_Position(step,2) - EV_Position(step,2))^2) <= 50
                    EV_NEARBY = true;
                    EV_proximity_idx(step) = true;
                    end
                end
     pause(0.0005);
            end
        else
        traci.close();
        randomSeed = randomSeed + 11;
        escapeFlag = true; 
        main_loop = main_loop + 1
        end
        step = step + 1;
    end
end

% Final close to ensure TraCI is completely closed
traci.close();

     %% 
     
     %% 
 function speed = getSpeed(vehID)
%getSpeed Get the vehicle speed.
%   speed = getSpeed(VEHID) Returns the speed in m/s of the named vehicle 
%   within the last step.
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: getSpeed.m 48 2018-12-26 15:35:20Z afacostag $
import traci.constants
speed = traci.vehicle.getUniversal(constants.VAR_SPEED, vehID);
end 

function setSpeed(vehID, speed)
%setSpeed Sets the speed in m/s for the named vehicle within the last step.
%   setSpeed(VEHID,SPEED) Sets the speed in m/s for the named vehicle 
%   within the last step.
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: setSpeed.m 48 2018-12-26 15:35:20Z afacostag $
import traci.constants
traci.sendDoubleCmd(constants.CMD_SET_VEHICLE_VARIABLE, constants.VAR_SPEED, vehID, speed);
end
