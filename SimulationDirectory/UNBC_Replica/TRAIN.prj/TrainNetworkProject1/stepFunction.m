function [nextState, reward, escapeFlag, LoggedSignals] = stepFunction(Action,LoggedSignals)

simulation_duration = 1100;
signals = struct();
escapeFlag = false;
collisionFlag = false;

stateMatrix = zeros(simulation_duration, 31);

%STEP 9 RETRIEVE THE CURRENT STATE
%LoggedSignals.state = LoggedSignals.state; %placing here to avoid confusion but not needed

if nargin < 2
    Action = 1;
end

%STEP 10 APPLY THE ACTION 
switch Action 
    case 1 
        % Do nothing 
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
        setSpeed('Ego', speed);
        end
    otherwise
        warning('Error: Invalid action');
end

if nargin < 4 
    reward = 0;
    LoggedSignals.state = zeros(1,31);
    LoggedSignals.time_step = 1;
    nextState = LoggedSignals.state;
    LoggedSignals.vehicles_in_simulation = {};

else

%STEP 11 ADVANCE THE SIMULATION ONE STEP
traci.simulation.step();

%STEP 12 GET THE NEW STATE (nextState)
LoggedSignals.vehicles_in_simulation = traci.vehicle.getIDList();
colliding_ID_list = getCollidingVehiclesIDList();

if ismember('Ego', colliding_ID_list)
    remove('Ego', colliding_ID_list)
    collisionFlag = true;
elseif ismember('EV', colliding_ID_list)
    remove('EV', colliding_ID_list)
    collisionFlag = true;
end

if LoggedSignals.time_step <= 405
    signals.time = 0;
    signals.number_of_vehicles = 0;
    signals.speeds = 0;
    signals.vehicleType = cell(20, 1);
    signals.positions = 0;
elseif LoggedSignals.time_step > 405 && ismember('EV', LoggedSignals.vehicles_in_simulation) && ismember('Ego', LoggedSignals.vehicles_in_simulation)
    signals.time = getTime();
    signals.number_of_vehicles = length(LoggedSignals.vehicles_in_simulation);
    signals.vehicleType = cell(signals.number_of_vehicles, 1);
    signals.positions = cell(signals.number_of_vehicles,1);
    for i = 1:length(LoggedSignals.vehicles_in_simulation)
        signals.speeds(i,:) = getSpeed(LoggedSignals.vehicles_in_simulation{i});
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

    for i = 1:length(LoggedSignals.vehicles_in_simulation)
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
    LoggedSignals.state = [EVpresent position_speed_rowVector];
    stateMatrix(LoggedSignals.time_step,:) = LoggedSignals.state;
    %%%% creating output array code
    escapeFlag = false;
else
    escapeFlag = true;
    traci.close();
end
LoggedSignals.time_step = LoggedSignals.time_step + 1;
end


%STEP 13 CALCULATE THE REWARD 
reward = computeReward(collisionFlag, LoggedSignals, Action);

%STEP 14 CHECK IF EPISODE IS DONE % 
if collisionFlag == true
    escapeFlag = true;
end
escapeFlag = end_of_episode_check(escapeFlag);

%STEP 15 UPDATE THE nextState with state
nextState = LoggedSignals.state;

%STEP 16 RETURN nextState, reward, escapeFlag, currentState
return
end