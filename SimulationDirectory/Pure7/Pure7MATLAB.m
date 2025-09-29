clear all
close all
clc

import traci.constants

% Get the filename of the example scenario
[scenarioPath,~,~] = fileparts(which(mfilename));
% scenarioPath = [scenarioPath '\inter_palmas'];
cd(scenarioPath);

traci.start('sumo-gui -c ./Pure7SUMOConfig.sumocfg --start --quit-on-end');

duration =  500;

vehicleName = 'Cheeta';
vehicleName2 = 'Zebra2';

position1 = zeros(duration, 2); 
position2 = zeros(duration, 2);
speed1 = zeros(duration,1);
speed2 = zeros(duration,1);

for step = 1: duration
    traci.simulation.step();
    vehicle_ids = traci.vehicle.getIDList();
    
    if ismember(vehicleName, vehicle_ids)
        position1(step,:) = traci.vehicle.getPosition(vehicleName);
        speed1(step) = getSpeed(vehicleName);
    else
        position1(step,:) = [NaN, NaN];
    end
    disp(['Step: ', num2str(step), ', Position: ', num2str(position1(step, :))]);
    
    
    if ismember(vehicleName2, vehicle_ids)
        position2(step,:) = traci.vehicle.getPosition(vehicleName2);
        speed2(step) = getSpeed(vehicleName2);
    else
        position2(step,:) = [NaN, NaN];
    end
    disp(['Step: ', num2str(step), ', Position: ', num2str(position2(step, :))]);
    
    if sqrt((position2(step,2)-position1(step,2))^2+(position2(step,1)-position1(step,1))^2) < 100
        slowDown('Zebra1',0,5)
        if getLaneIndex('Zebra1') ~= 0
            changeLane('Zebra1',0,5)
        end
    end
    
    if sqrt((position2(step,2)-position1(step,2))^2+(position2(step,1)-position1(step,1))^2) < 100
        slowDown('Zebra2',0,5)
        if getLaneIndex('Zebra2') ~= 0
            changeLane('Zebra2',0,5)
        end
    end
    
    if sqrt((position2(step,2)-position1(step,2))^2+(position2(step,1)-position1(step,1))^2) < 100
        slowDown('Zebra3',0,5)
        if getLaneIndex('Zebra3') ~= 0
            changeLane('Zebra3',0,5)
        end
    end
    
    pause(0.05);
end

traci.close();
%% 
 function slowDown(vehID, speed, duration)
%slowDown Reduces the speed of the vehicle.
%   slowDown(VEHID,SPEED,DURATION) Reduces the speed of the vehicle to the 
%   given for the given amount of time.
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: slowDown.m 51 2018-12-30 22:32:29Z afacostag $
import traci.constants
if duration >= 1000
    warning('API change now handles duration as floating point seconds');
end
global message
traci.beginMessage(constants.CMD_SET_VEHICLE_VARIABLE, constants.CMD_SLOWDOWN,...
    vehID, 1+4+1+8+1+8);
message.string = [message.string uint8(sscanf(constants.TYPE_COMPOUND,'%x')) ...
    traci.packInt32(2) uint8(sscanf(constants.TYPE_DOUBLE,'%x')) ...
    traci.packInt64(speed) uint8(sscanf(constants.TYPE_DOUBLE,'%x')) ...
    traci.packInt64(duration)];
traci.sendExact();
 end
 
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
 %% 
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
%% 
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
 %% 
 function angle = getAngle(vehID)
%getAngle Get the angle of the vehicle.
%   angle = getAngle(VEHID) Returns the angle in degrees of the named 
%   vehicle within the last step. 
%   Copyright 2019 Universidad Nacional de Colombia,
%   Politecnico Jaime Isaza Cadavid.
%   Authors: Andres Acosta, Jairo Espinosa, Jorge Espinosa.
%   $Id: getAngle.m 48 2018-12-26 15:35:20Z afacostag $
import traci.constants
angle = traci.vehicle.getUniversal(constants.VAR_ANGLE, vehID);
 end

