function reward = computeReward(collisionFlag, LoggedSignals, Action)

reward = 0;

if collisionFlag == true
    reward = reward - 200;
end

if ismember('EV', LoggedSignals.vehicles_in_simulation) && ismember('Ego', LoggedSignals.vehicles_in_simulation)
    try
        if getLaneIndex('EV') == getLaneIndex('Ego') && LoggedSignals.state(1) == 1
            reward = reward - 5;
        end
    catch ex
        disp('Having trouble here');
    end
end

if Action == 2 || Action == 3
    reward = reward - 1;
end

if ismember('EV', LoggedSignals.vehicles_in_simulation) && ismember('Ego', LoggedSignals.vehicles_in_simulation)
    try
        if LoggedSignals.state(1) == 1 && getSpeed('Ego') > getSpeed('EV')
            reward = reward - 1;
        end
    catch ex
        disp('Having trouble here');
    end
end

if ismember('EV', LoggedSignals.vehicles_in_simulation) && ismember('Ego', LoggedSignals.vehicles_in_simulation)
    try
        if getLaneIndex('EV') ~= getLaneIndex('Ego') && LoggedSignals.state(1) == 1 
            reward = reward + 1;
        end
    catch ex
        disp('Having trouble here');
    end
end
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

