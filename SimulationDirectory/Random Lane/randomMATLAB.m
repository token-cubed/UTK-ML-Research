clear all 
close all 
clc

import traci.constants
main_loop = 0;

while main_loop < 20
    
    escapeFlag = false;
    [scenarioPath,~,~] = fileparts(which(mfilename));
    cd(scenarioPath);
    
    % Generate a random seed using MATLAB's randi function for variability
    seed = num2str(randi([1, 1e6]));
    config_file = './randomSUMOConfig.sumocfg'; % Replace with your actual config file
    command = ['sumo-gui -c ', config_file, ' --start --quit-on-end --seed ', seed];
    traci.start(command);
    for k = 1:20 
        traci.simulation.step();
        pause(0.1);
    end
    
 traci.close();
 main_loop = main_loop + 1;
end

 