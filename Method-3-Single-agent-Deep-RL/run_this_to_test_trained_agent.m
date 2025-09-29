import traci.constants
[scenarioPath,~,~] = fileparts(which(mfilename));
cd(scenarioPath);

load('.\Agents\2785_episode_agent.mat', 'agent');

stateInfo = rlNumericSpec([1 31]);
actionInfo = rlFiniteSetSpec([1 2 3 4 5]);

environment = rlFunctionEnv(stateInfo,actionInfo,@stepFunction,@ResetFcn);

simOptions = rlSimulationOptions('MaxSteps',1100);


for i = 1:100

experience = sim(environment,agent,simOptions);

end