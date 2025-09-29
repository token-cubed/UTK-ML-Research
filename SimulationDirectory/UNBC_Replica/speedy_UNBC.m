
import traci.constants

[scenarioPath,~,~] = fileparts(which(mfilename));
cd(scenarioPath);

seed = num2str(randi([1, 1e9]));
config_file = './ReplicaSUMOConfig.sumocfg';
command = ['sumo-gui -c ', config_file, ' --start --quit-on-end --seed ', seed];
traci.start(command);

simulation_duration = 1100;
signals = struct();
LoggedSignals.time_step = 1;
%escapeFlag = false;

for i = 1:10
    traci.simulation.step()
    LoggedSignals.time_step = i;
end

if LoggedSignals.time_step > 1 
end