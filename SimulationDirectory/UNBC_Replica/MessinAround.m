clear all 
close all 
clc

import traci.constants

%main loop repeats the entire simulation from start to finish
main_loop = 0;
while main_loop < 1
    
    % Establish a path 
    [scenarioPath,~,~] = fileparts(which(mfilename));
    cd(scenarioPath);
    
    % Generate a random seed using MATLAB's randi function for variability
    seed = num2str(randi([1, 1e9]));
    config_file = './ReplicaSUMOConfig.sumocfg';
    command = ['sumo-gui -c ', config_file, ' --start --quit-on-end --seed ', seed];
    traci.start(command);

    %Predefine arrays/structures to save compute
    Ego_Position = zeros(1500, 2);
    EV_Position = zeros(1500, 2);
    EV_proximity_idx = zeros(1500,1);
    Traffic_Positions = struct();
    Awareness_Sphere_Large = struct();
    Awareness_Sphere_Small = struct();
    EV_NEARBY = false;
    duration = 1100; 
    escapeFlag = false; 
    showLane = true;
    
    %This allows all the cars to enter the simulation
    for k = 1:500
        traci.simulation.step();
        %pause(0.0005);
    end
    
    %collect vehicle ID list
    traci.simulation.step();
    vehicle_names = traci.vehicle.getIDList();
    vehicle_names = vehicle_names';
    %pause(0.0005);
    
    %This loop will gather most of the relevant information for our state. 
    %escapeFlag will be true when all vehicles leave the simulation 
    step = 502;
    while step <= duration && escapeFlag == false
	
        %advance the simulation one step and document vehicles_in_simulation
        traci.simulation.step();
        vehicles_in_simulation = traci.vehicle.getIDList();
    
        %if vehicles are in the simulation --> collect their information
        %else exit this simulation and return to main_loop for another
        if ~isempty(vehicles_in_simulation)
            
            %if the EV is in the simulation, store its position in the EV_Position array
            if ismember('EV', vehicles_in_simulation)
                EV_Position((step),:) = traci.vehicle.getPosition(vehicle_names{strcmp(vehicle_names, 'EV')});
            end

            %if the Ego is in the simulation, store its position in the Ego_Position array
            if ismember('Ego', vehicles_in_simulation)
                Ego_Position((step),:) = traci.vehicle.getPosition(vehicle_names{strcmp(vehicle_names, 'Ego')}); 
                if showLane
                    getLaneIndex('Ego')
                    showLane = false;
                end
            end

            %if statement checks if Ego and EV are still in the simulation
            if Ego_Position(step,1) ~= 0 && EV_Position(step,1) ~= 0
       
                %collect indexes of vehicles in simulation 
                %delete Ego and EV and save the rest in the current_traffic_names array
                [current_vehicles, idx_present] = ismember(vehicles_in_simulation, vehicle_names);
                current_traffic_names = vehicles_in_simulation(current_vehicles);
                removeidx = strcmp(current_traffic_names, 'Ego') | strcmp(current_traffic_names, 'EV');
                current_traffic_names(removeidx) = [];

                %for each vehicle in traffic collect its position
                step_positions = []; 
                for i = 1:length(current_traffic_names)
                    traffic_name = current_traffic_names{i};
                    position = traci.vehicle.getPosition(traffic_name);
                    %this appends current position to the end of step_positions array               
                    step_positions = [step_positions; position];
                end
            
                %once all the positions for this step have been collected, store them along with their names in 
                %the TrafficPositions structure
                Traffic_Positions(step).names = current_traffic_names;
                Traffic_Positions(step).positions = step_positions;

                step_positions = []; 
                sphere_of_names = [];
      

                    %this loop will create our sphere_of_awareness, which is the
                    %maximum distance & number of cars that the Ego can perceive
                    for i = 1:length(current_traffic_names)
                    
                        %if any of the traffic are within 50 m collect their positions and names   
                        if sqrt((Ego_Position(step,1) - Traffic_Positions(step).positions(i,1))^2 ...
                        + (Ego_Position(step,2) - Traffic_Positions(step).positions(i,2))^2) <= 50
                            traffic_name = current_traffic_names{i};
                            position = traci.vehicle.getPosition(traffic_name);
                            step_positions = [step_positions; position];  
                            sphere_of_names = [sphere_of_names; traffic_name];     
                        end 
                    end
                
             
                %pause(0.0005);

                %check if the EV is close. If it is, we will
                %need to add it to the sphere of names
                if sqrt((Ego_Position(step,1) - EV_Position(step,1))^2 ...
                    + (Ego_Position(step,2) - EV_Position(step,2))^2) <= 50
                        EV_NEARBY = true;
                        EV_proximity_idx(step) = true;
                        step_positions = [step_positions; traci.vehicle.getPosition('EV')];  
                        sphere_of_names = [sphere_of_names; {'EV'}];
                 else 
                        EV_NEARBY = false;
                 end

            %create the large awareness sphere using the sphere of names
            %and the positions of the EV and traffic cars
            Awareness_Sphere_Large(step).positions = step_positions;
            Awareness_Sphere_Large(step).names = sphere_of_names;
            
            %if there are vehicles present but EV and Ego aren't both in the simulation, escapeFlag is true
            else
                escapeFlag = true;
                main_loop = main_loop +1;
            end
          
        %if there's no vehicles in the simulation escapeFlag is true    
        else
            escapeFlag = true;
            main_loop = main_loop + 1;
        end
        
        step = step + 1;
    end
traci.close();
end

% Final close to ensure TraCI is completely closed
traci.close();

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

  function laneIndex = getLaneIndex(vehID)
%getLaneIndex Returns the index of the lane where the vehicle was in the last step.
%   laneIndex = getLaneIndex(VEHID) Returns the index of the lane the named
%   vehicle was at within the last step.
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: getLaneIndex.m 48 2018-12-26 15:35:20Z afacostag $
import traci.constants
laneIndex = traci.vehicle.getUniversal(constants.VAR_LANE_INDEX, vehID);
  end

