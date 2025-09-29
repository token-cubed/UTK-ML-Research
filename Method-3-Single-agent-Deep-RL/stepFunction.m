function [nextState, reward, escapeFlag, LoggedSignals] = stepFunction(Action,LoggedSignals)

% pause(0.1);

if nargin >= 2

    collisionFlag = false;
    escapeFlag = false;

    switch Action
        case 1
        case 2
            if ismember('Ego', LoggedSignals.vehicles_in_simulation)
                lane = getLaneIndex('Ego');
                if lane == 0 || lane == 1
                    new_lane = lane + 1;
                    changeLane('Ego', new_lane, 5);
                else
                    collisionFlag = true;
                end
            end
        case 3
            if ismember('Ego', LoggedSignals.vehicles_in_simulation)
                lane = getLaneIndex('Ego');
                if lane == 2 || lane == 1
                    new_lane = lane - 1;
                    changeLane('Ego', new_lane, 5);
                else 
                    collisionFlag = true;
                end
            
            end
        case 4
            if ismember('Ego', LoggedSignals.vehicles_in_simulation)
                speed = getSpeed('Ego')+3;
                setSpeed('Ego', speed);
            end
        case 5
            if ismember('Ego', LoggedSignals.vehicles_in_simulation)
                speed = getSpeed('Ego')-5;
                if speed >= 5
                    setSpeed('Ego', speed);
                end
            end
        otherwise
            warning('Error: Invalid action');
    end
    
    % pause(0.2);
    traci.simulation.step();

    colliding_ID_list = getCollidingVehiclesIDList();
    %collect the vehicle IDS of the vehicles in the simulation and add it to LoggedSignals
    LoggedSignals.vehicles_in_simulation = traci.vehicle.getIDList();

    if ismember('Ego', colliding_ID_list)
        collisionFlag = true;
    elseif ismember('EV', colliding_ID_list)
        collisionFlag = true;
    end

    if collisionFlag == false
        %predefining this signals structure for performance
        signals.time = 0;
        signals.number_of_vehicles = 0;
        signals.speeds = 0;
        signals.vehicleType = 0;
        signals.positions = 0;

        %simulation_duration --> what are the max number of time_steps we want the simulation to last?
        %whether this represents seconds, milliseconds, etc. depends on what you defined for step-length value in the configuration file.
        %my configuration file has step-length of 0.1, so each time_step will be 0.1 seconds long and the entire simulation will
        %last a maximum of 110 seconds.
        LoggedSignals.simulation_duration = 1100;

        %creating our LoggedSignals structure which will be passed by the ResetFcn to the stepFunction
        LoggedSignals.state = zeros(1, 31);
        % LoggedSignals.stateMatrix = zeros(LoggedSignals.simulation_duration, 31);
        % LoggedSignals.time_step = 1;
        LoggedSignals.escapeFlag = false;

        %collect the vehicle IDS of the vehicles in the simulation and add it to LoggedSignals
        LoggedSignals.vehicles_in_simulation = traci.vehicle.getIDList();

        %if the time step >= 405 and both Ego and EV are in the simulation, collect the first observation.
        if ismember('EV', LoggedSignals.vehicles_in_simulation) && ismember('Ego', LoggedSignals.vehicles_in_simulation)

            %get the time
            %set the vehicleType and positions cell arrays to the size of the number of vehicles in the simulation.
            signals.time = getTime();
            signals.number_of_vehicles = length(LoggedSignals.vehicles_in_simulation);
            signals.vehicleType = cell(signals.number_of_vehicles, 1);
            signals.positions = cell(signals.number_of_vehicles,1);


            %for every vehicle in the simulation, get their speed and add it to the signals.speeds array
            for i = 1:signals.number_of_vehicles
                signals.speeds(i,:) = getSpeed(LoggedSignals.vehicles_in_simulation{i});

                %if the current vehicle is 'EV' set the cell at index i in vehicleType to 'EV'
                %also, get the position (x,y) and set it to index i in positions
                %repeat for vehicles of 'Ego' type and 'Traffic' type
                if LoggedSignals.vehicles_in_simulation{i} == "EV"
                    signals.vehicleType{i} = 'EV';
                    signals.positions{i} = getPosition('EV');
                elseif LoggedSignals.vehicles_in_simulation{i} == "Ego"
                    signals.vehicleType{i} = 'Ego';
                    signals.positions{i} = getPosition('Ego');
                else
                    signals.vehicleType{i} = 'Traffic';
                    signals.positions{i} = getPosition(LoggedSignals.vehicles_in_simulation{i});
                end
            end


            %strcmp will compare every item in signals.vehicleType to 'EV' and return a logical vector
            %find will then determine the index at which the logical vector == 1;
            %we will use that index to assign the correct position from signals.positions to EVposition
            %repeat for the 'Ego'
            index = find(strcmp('EV', signals.vehicleType));
            EVposition = signals.positions(index);

            index = find(strcmp('Ego', signals.vehicleType));
            Egoposition = signals.positions(index);


            %distance formula checks if the EV is in the observation range of the Ego
            %if it's 100 meters away or less, we will set the flag to 1
            if sqrt((Egoposition{1}(1) - EVposition{1}(1))^2 + (Egoposition{1}(2)-EVposition{1}(2))^2) <= 100
                EVpresent = 1;
            else
                EVpresent = 0;
            end



            %for every vehicle in the simulation -
            %if their distance is 100 meters or less from the Ego and is not equal to zero (which means we are
            %comparing the Ego to itself) then store the positions in the statePositions array
            %store their speeds in the stateSpeed array
            for i = 1:signals.number_of_vehicles
                if sqrt((Egoposition{1}(1) - signals.positions{i}(1))^2 + (Egoposition{1}(2)-signals.positions{i}(2))^2) <= 100 ...
                        && sqrt((Egoposition{1}(1) - signals.positions{i}(1))^2 + (Egoposition{1}(2)-signals.positions{i}(2))^2) ~= 0
                    statePositions(i, 1:2) = signals.positions{i}(1:2);
                    stateSpeed(i,1) = signals.speeds(i);
                end
            end

            % This block will test if there are any vehicles in the observation range.
            % if there are none, the state will be all zeros and the function will return
            try
                testThis = stateSpeed(1);
            catch ex
                LoggedSignals.state = zeros(1, 31);
                LoggedSignals.time_step = LoggedSignals.time_step + 1;
                LoggedSignals.stateMatrix(LoggedSignals.time_step,:) = LoggedSignals.state;


                reward = computeReward(collisionFlag, LoggedSignals, Action);
                escapeFlag = end_of_episode_check(escapeFlag);
                nextState = LoggedSignals.state;
                % pause(1);
                return
            end


            %all(statePositions == 0, 2) will return a logical vector for the places where the rows are all zero
            %use this value to delete the zeros from statePositions and stateSpeed
            rowsWithZeros = all(statePositions == 0, 2);
            statePositions = statePositions(~rowsWithZeros, :);
            stateSpeed = stateSpeed(stateSpeed ~= 0);

            %number_of_elements contains the number of vehicles in the observation range
            number_of_elements = numel(stateSpeed);

            %warns when the observation state only has one element. This has been known to cause strange behavior.
            % if number_of_elements == 1
            %     disp('The observation state has only one element');
            % end

            %for each vehicle in the observation range -
            %compute the vehicle distance (with distance formula) from the Ego and store it in state_distances
            for i = 1:number_of_elements
                state_distances(i,:) = sqrt((Egoposition{1}(1) - statePositions(i,1))^2 + (Egoposition{1}(2)-statePositions(i,2))^2);
            end

            try
                testThis = state_distances(1);
            catch ex
                LoggedSignals.state = zeros(1, 31);
                LoggedSignals.time_step = LoggedSignals.time_step + 1;
                LoggedSignals.stateMatrix(LoggedSignals.time_step,:) = LoggedSignals.state;


                reward = computeReward(collisionFlag, LoggedSignals, Action);
                escapeFlag = end_of_episode_check(escapeFlag);
                nextState = LoggedSignals.state;
                % pause(1);
                return
            end

            %sort function sorts state_distances in ascending order
            %their original indexes will be stored in sortedIDX
            [state_distances_sorted, sortedIDX] = sort(state_distances, 'ascend');

            %use sortedIDX to rearrange stateSpeed and statePositions.
            %This ensures that each position value is aligned with its corresponding speed value.
            state_speed_sorted = stateSpeed(sortedIDX);
            state_positions_sorted = statePositions(sortedIDX,:);


            %if there are more than 10 elements in the sorted arrays truncate them to contain only 10 items
            if number_of_elements > 10
                state_speed_sorted = state_speed_sorted(1:10);
                state_positions_sorted = state_positions_sorted(1:10,:);
                state_distances_sorted = state_distances_sorted(1:10);


                %if there are less than 10 elements in the sorted arrays pad them with zeros so they have exactly 10
            elseif number_of_elements < 10
                % Pad the array to 10 elements with zeros (or any other value)
                state_speed_sorted(number_of_elements+1:10,:) = 0;
                state_positions_sorted(number_of_elements+1:10,:) = 0;
                state_distances_sorted(number_of_elements+1:10,:) = 0;
            end


            % %this changes state_speed_sorted to a column vector if it is a row vector
            % if size(state_speed_sorted,1) == 1 && length(state_speed_sorted) == 10
            %     state_speed_sorted = state_speed_sorted';
            % end

            %this matrix is not used in any calculations but is helpful for debugging
            %allows you to see the speeds, positions, and distances of vehicles in observation range side by side
            %rows are ordered by the proximity to the Ego, with the first row being the closest vehicle
            comparison_matrix = [state_distances_sorted state_positions_sorted state_speed_sorted];


            %creates a vector containing only the positions and speeds of the vehicles in the observation range
            position_speed_state_matrix = [state_positions_sorted state_speed_sorted];

            % this flattens the position_speed_state_matrix into a 30 element row vector
            %reshape function will take the given matrix and reshape it to the provided dimensions
            %position_speed_state_matrix' transposes the original 10 x 3 matrix to a 3 x 10 matrix
            % 1 is the row dimension
            %[] automatically calculates the number of columns needed
            position_speed_rowVector = reshape(position_speed_state_matrix', 1, []);

            % the EVpresent flag is concatenated at the beginning of position_speed_rowVector & assigned to LoggedSignals.state
            LoggedSignals.state = [EVpresent position_speed_rowVector];

            % preserves the state in the stateMatrix which allows us to see the different state at each time_step since the start of the simulation
            % remember that the observations don't begin until time_step = 405
            LoggedSignals.stateMatrix(LoggedSignals.time_step,:) = LoggedSignals.state;

            %increment the time_step
            LoggedSignals.time_step = LoggedSignals.time_step + 1;

        else
            escapeFlag = true;
        end
    end

    if collisionFlag == true
        LoggedSignals.time_step = LoggedSignals.time_step + 1;
        LoggedSignals.state = zeros(1,31);
        LoggedSignals.stateMatrix(LoggedSignals.time_step,:) = LoggedSignals.state;
        escapeFlag = true;
    end

    reward = computeReward(collisionFlag, LoggedSignals, Action);
    escapeFlag = end_of_episode_check(escapeFlag);
    nextState = LoggedSignals.state;

end

if nargin < 2
    LoggedSignals = 0; 
    reward = 0;
    escapeFlag = 0;
    nextState = 0;
    traci.close();
end

% pause(0.1);
return
end

%% Traci Functions 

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

