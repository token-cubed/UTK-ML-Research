clear all
close all
clc

import traci.constants

% Establish a path
[scenarioPath,~,~] = fileparts(which(mfilename));
cd(scenarioPath);

% Generate a random seed using MATLAB's randi function for variability
seed = num2str(randi([1, 1e9]));
config_file = './ReplicaSUMOConfig.sumocfg';
command = ['sumo-gui -c ', config_file, ' --start --quit-on-end --seed ', seed];
traci.start(command);

simulation_duration = 1100;
signals = struct();
escapeFlag = false;
time_step = 0;
action = 1;
stateMatrix = zeros(simulation_duration, 31);

while escapeFlag == false
    
    [state, escapeFlag, time_step] = advanceSimulation_oneStep(time_step,action);
    
    if escapeFlag == false
    currentState = state;
    nextState = executeAction(action, time_step);
    else
        %end of simulation
    end
    
end


function [state, escapeFlag, time_step] = advanceSimulation_oneStep(time_step, action)
 state = zeros(1, 31); % Default state
 escapeFlag = false; % Default escape flag
 time_step = time_step + 1;

traci.simulation.step();
vehicles_in_simulation = traci.vehicle.getIDList();
colliding_ID_list = getCollidingVehiclesIDList();

if ismember('Ego', colliding_ID_list)
    remove('Ego', colliding_ID_list)
elseif ismember('EV', colliding_ID_list)
    remove('EV', colliding_ID_list)
end

if time_step <= 405 
    signals.time = 0;
    signals.number_of_vehicles = 0;
    signals.speeds = 0;
    signals.vehicleType = cell(20, 1);
    signals.positions = 0;
elseif time_step > 405 && ismember('EV', vehicles_in_simulation) && ismember('Ego', vehicles_in_simulation)
    signals.time = getTime();
    signals.number_of_vehicles = length(vehicles_in_simulation);
    signals.vehicleType = cell(signals.number_of_vehicles, 1);
    signals.positions = cell(signals.number_of_vehicles,1);
    for i = 1:length(vehicles_in_simulation)
        signals.speeds(i,:) = getSpeed(vehicles_in_simulation{i});
        if vehicles_in_simulation{i} == "EV"
            signals.vehicleType{i} = 'EV';
            signals.positions{i} = getPosition('EV');
        elseif vehicles_in_simulation{i} == "Ego"
            signals.vehicleType{i} = 'Ego';
            signals.positions{i} = getPosition('Ego');
        else
            signals.vehicleType{i} = 'Traffic';
            signals.positions{i} = getPosition(vehicles_in_simulation{i});
        end
    end
    %%%% creating output array code
    searchString = 'EV';
    indices = find(strcmp(searchString, signals.vehicleType));
    EVposition = signals.positions(indices);
    
    searchString = 'Ego';
    indices = find(strcmp(searchString, signals.vehicleType));
    Egoposition = signals.positions(indices);
    
    if sqrt((Egoposition{1}(1) - EVposition{1}(1))^2 + (Egoposition{1}(2)-EVposition{1}(2))^2) <= 100
        EVpresent = 1;
    else
        EVpresent = 0;
    end
    
    for i = 1:length(vehicles_in_simulation)
        if sqrt((Egoposition{1}(1) - signals.positions{i}(1))^2 + (Egoposition{1}(2)-signals.positions{i}(2))^2) <= 100 ...
                && sqrt((Egoposition{1}(1) - signals.positions{i}(1))^2 + (Egoposition{1}(2)-signals.positions{i}(2))^2) ~= 0
            statePositions(i, 1:2) = signals.positions{i}(1:2);
            stateSpeed(i,1) = signals.speeds(i);
        end
    end
    
    rowsWithZeros = any(statePositions == 0, 2);
    statePositions_noZeros = statePositions(~rowsWithZeros, :);
    stateSpeed_noZeros = stateSpeed(stateSpeed ~= 0);
    for i = 1:length(statePositions_noZeros)
        statePositions_noZerosDistance(i,:) = sqrt((Egoposition{1}(1) - statePositions_noZeros(i,1))^2 + (Egoposition{1}(2)-statePositions_noZeros(i,2))^2);
        [statePositions_noZerosDistance_Sorted, sortedIDX] = sort(statePositions_noZerosDistance, 'ascend');
        sortedStateSpeed_noZeros = stateSpeed_noZeros(sortedIDX);
        sortedStatePositions_noZeros = statePositions_noZeros(sortedIDX,:);
    end
    
    
    if length(sortedStateSpeed_noZeros) > 10
        sortedStateSpeed_noZeros = sortedStateSpeed_noZeros(1:10);
        sortedStatePositions_noZeros = sortedStatePositions_noZeros(1:10,:);
    elseif length(sortedStateSpeed_noZeros) < 10
        % Pad the array to 10 elements with zeros (or any other value)
        sortedStateSpeed_noZeros(length(sortedStateSpeed_noZeros)+1:10) = 0;
        sortedStatePositions_noZeros(length(sortedStatePositions_noZeros)+1:10,:) = 0;
    end
    
    position_speed_state_matrix = [sortedStatePositions_noZeros sortedStateSpeed_noZeros];
    position_speed_rowVector = reshape(position_speed_state_matrix', 1, []);
    state = [EVpresent position_speed_rowVector];
    stateMatrix(time_step,:) = state;
    %%%% creating output array code
    escapeFlag = false;
else
    state = zeros(1, 31);
    escapeFlag = true;
    traci.close();
end
end

function time = getTime()
%getTime  Returns the current simulation time in s.
%   time = getTime() Returns the current simulation time in s.
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: getTime.m 54 2019-01-03 15:41:54Z afacostag $
import traci.constants
time = traci.simulation.getUniversal(constants.VAR_TIME);
end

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

function position = getPosition(vehID)
%getPosition Returns the position of the named vehicle within the last step.
%   position = getPosition(VEHID) Returns the x,y position of the named 
%   vehicle within the last step.
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: getPosition.m 48 2018-12-26 15:35:20Z afacostag $
import traci.constants
position = traci.vehicle.getUniversal(constants.VAR_POSITION, vehID);
end

function changeLane(vehID, laneIndex, duration)
%changeLane Make the vehicle to switch the lane.
%   changeLane(VEHID,LANEINDEX,DURATION) Makes the vehicle with ID VEHID to
%   change the lane to the specified in the index LANEINDEX for the given
%   time duration.
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: changeLane.m 51 2018-12-30 22:32:29Z afacostag $
import traci.constants
global message
if duration > 1000
    warning('API change now handles duration as floating point seconds');
end
traci.beginMessage(constants.CMD_SET_VEHICLE_VARIABLE, constants.CMD_CHANGELANE,...
    vehID, 1+4+1+1+1+8);
message.string = [message.string uint8(sscanf(constants.TYPE_COMPOUND,'%x')) ...
    traci.packInt32(2) uint8([sscanf(constants.TYPE_BYTE,'%x') ...
    laneIndex sscanf(constants.TYPE_DOUBLE,'%x')]) ...
    traci.packInt64(duration)];
traci.sendExact();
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

function collidingIDList = getCollidingVehiclesIDList()
%getCollidingVehiclesIDList
%   collidingIDList = getCollidingVehiclesIDList()
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: getCollidingVehiclesIDList.m 54 2019-01-03 15:41:54Z afacostag $
import traci.constants
collidingIDList = traci.simulation.getUniversal(constants.VAR_COLLIDING_VEHICLES_IDS);
end

function remove(vehID, reason)
%remove Remove vehicle.
%   remove(VEHID,REASON)  Remove vehicle with the given ID for the given 
%   reason. Reasons are defined in traci.constants and start with REMOVE_
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: remove.m 48 2018-12-26 15:35:20Z afacostag $
import traci.constants
if nargin < 2
    reason = sscanf(constants.REMOVE_VAPORIZED,'%x');
end
traci.sendByteCmd(constants.CMD_SET_VEHICLE_VARIABLE, constants.REMOVE, vehID, reason);
end

function doNothing()
%this function does nothing
end

function nextState = executeAction(selectedAction, time_step)
    switch selectedAction
        case 1 
            doNothing();
            [state, escapeFlag, time_step]= advanceSimulation_oneStep(selectedAction, time_step);
            nextState = state;
        case 2 
            %turn left
            changeLane('Ego', getLaneIndex('Ego')+ 1, 5);
            [state, escapeFlag, time_step]= advanceSimulation_oneStep(selectedAction, time_step);
            nextState = state;
        case 3
            %turn right
            changeLane('Ego', getLaneIndex('Ego')-1, 5);
            [state, escapeFlag, time_step]= advanceSimulation_oneStep(selectedAction, time_step);
            nextState = state;
        case 4
            %speed up 
            setSpeed('Ego', getSpeed('Ego')+3);
            [state, escapeFlag, time_step]= advanceSimulation_oneStep(selectedAction, time_step);
            nextState = state;
        case 5
            %slowdown
            setSpeed('Ego', getSpeed('Ego')-5);
            [state, escapeFlag, time_step]= advanceSimulation_oneStep(selectedAction, time_step);
            nextState = state;
        otherwise
            warning('Error: Invalid action');
    end
end