clc
clearvars
cleanupSUMO();
%% Summary

%% Initialize Variables 

%% Additional Settings

timecheck = 0;
%% Routing Data

%% %% Main Program
% Attempts have been made to incorporate the Caddies into the simulation
% with minimal interference/disruption of the legacy code.
sumoSet.Net = 'NegotiationMk2ActuatedComparison.net.xml';%'MicroShallowfordTraci.net.xml';
sumoSet.Route = 'PredictiveTestbench.rou.xml';
sumoSet.Add1 = 'Junc8ValidateSensorModified.add.xml';%'ArrivalTestSensorsMod.add.xml';
%sumoSet.Add1 = 'Junc8ValidateSensorModified.add.xml';
sumoSet.Add2 = 'V5ValidateSensor.add.xml';
sumoSet.Name = 'Junc8TestingPedestrian';%'SoloShallowfordTraci';
startTime = 17; %Allows for choosing when SUMO begins its simulation if you need a specific time to start
sumoSet = SUMOCaddyV2(sumoSet,startTime);  %Creates a .sumocfg file in case you need to mix and match components
%savefileName='SoloSanityTest.mat';
%% File Naming

agentOpts.sourcePath = append(pwd,'\',sumoSet.Name,'.sumocfg');
%% For GUI
%traci.start(['sumo-gui -c ' '"' agentOpts.sourcePath '"' ' --start']);
%% For Non-GUI
traci.start(['sumo -c ' '"' agentOpts.sourcePath '"' ' --start']);
%% Begin Program
while traci.simulation.getMinExpectedNumber() > 0 && timecheck <= 3601
    traci.simulation.step();   %This causes the Simulation to 
    timecheck = traci.simulation.getTime()-(startTime*3600);
    
end


save(savefileName,'ThroughputMod','delayCounter','delayPedCounter')
traci.close()
