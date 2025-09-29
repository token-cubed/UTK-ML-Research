%for this program to work, all vehicles must enter the simulation at the
%start 0.00
%for angle to give a value other than 90 there must be data collected from
%sublane movement 
%to do this set <lateral-resolution value = "0.1"/> in the configuration
%file

clear all 
close all 
clc

import traci.constants

[scenarioPath,~,~] = fileparts(which(mfilename));
cd(scenarioPath);

traci.start('sumo-gui -c ./Pure7SUMOConfig.sumocfg --start');

%how many steps do you want the simulation to last? 
duration = 500;

%advance the simulation one step and create a vector of vehicle IDs 
traci.simulation.step();
vehicle_ids = traci.vehicle.getIDList();

%we will use this value to iterate through loops to collect data on all
%vehicles 
numVehicles = length(vehicle_ids);

%position will be a matrix with the x,y values of the vehicles. 
%col1 and col2 will always be the position of the priority vehicle
position = zeros(duration, (2 * numVehicles));

%positionTemp is just a temporary tool to help input all position values
%into a single array
positionTemp = zeros(duration,2);

speed = zeros(duration, numVehicles);
angle = zeros(duration, numVehicles);
distFromPriority = zeros(duration, numVehicles);
whichLane = zeros(duration, numVehicles - 1);

for step = 1:duration
	traci.simulation.step();
    %iterate once for each number of vehicles to get position/speed/angle
    %of each 
	for index = 1:numVehicles
        %refer to attached note for explanation of this if/else block
		positionTemp(step,:) = traci.vehicle.getPosition(vehicle_ids{index});
        if index == 1 
            position(step,index) = positionTemp(step,1);
            position(step,index*2) = positionTemp(step,2);
        else
            position(step,(index*2)-1) = positionTemp(step,1);
            position(step,index*2) = positionTemp(step,2);
        end
		speed(step, index) = getSpeed(vehicle_ids{index});
		angle(step, index) = getAngle(vehicle_ids{index});
        distFromPriority(step, index) = sqrt((position(step,(index*2))-position(step,2))^2+(position(step,(index*2)-1)-position(step,1))^2);
    end
    
    %this is distance formula. If the distance between any vehicle and the
    %priority vehicle drops below accepted value the vehicle speed will
    %drop to zero for 5 seconds. Additionally if the vehicle is not in the
    %rightmost lane it will move over. 
    for count = 2:numVehicles
        if distFromPriority(step, count) < 200
                if getLaneIndex(vehicle_ids{count}) ~= 0
                    changeLane(vehicle_ids{count},0,3)
                elseif getLaneIndex(vehicle_ids{count}) == 0 % NEW CODE!!!
                    slowDown(vehicle_ids{count},0,0.01)
                end
        else 
        end
        whichLane(step, count - 1) = getLaneIndex(vehicle_ids{count});
    end
    pause(0.1);
end
traci.close();
angle = angle - 90;

mystuff = distFromPriority(:,2);
x = (1:length(mystuff))*0.1;
hold on 
yyaxis left
plot(x,distFromPriority(:,2),'LineWidth',2)
ylabel("Distance (meters)")

yyaxis right
plot(x,speed(:,2),'LineWidth',2)
ylabel("Speed (meters/second)")

xlabel("Time - seconds")
hold off

% Example data (angle is assumed to be defined in your workspace)
values = angle(:,2)';

% Create a new figure
figure;

% Define x and y for the bar plot
x = linspace(1, 50, length(values)); % Scale x to go from 1 to 50
y = [0 1]; % Define the height of each bar as 1 unit

% Create the X and Y mesh grids
[X, Y] = meshgrid(x, y);

% Create the Z matrix by replicating the values array vertically
Z = repmat(values, 2, 1);

% Use the surf function to create a colorbar effect
surf(X, Y, Z, 'EdgeColor', 'none');

% Customize the view
view(2);
colorbar;

% Set axis properties
xlabel('Time (s)'); % Label x-axis as time in seconds
ylabel('Value');
title('Trajectory');

% Add colorbar and set its label
h = colorbar;
ylabel(h, 'Value');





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
