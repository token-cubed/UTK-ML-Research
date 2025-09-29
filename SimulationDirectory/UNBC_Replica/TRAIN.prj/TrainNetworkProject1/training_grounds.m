%STEP 1 SETUP AND INITIALIZATION
import traci.constants
[scenarioPath,~,~] = fileparts(which(mfilename));
cd(scenarioPath);

%STEP 2 LOAD NEURAL NET 
path_to_net = 'C:\Users\jacob\Desktop\SimulationDirectory\UNBC_Replica\TRAIN.prj\TrainNetworkProject1\neural_net.mat';
load(path_to_net)

%STEP 3 DEFINE STATE / ACTION SPACES
stateInfo = rlNumericSpec([1 31]);
actionInfo = rlFiniteSetSpec([1 2 3 4 5]);

%STEP 4 CREATE Q-VALUE REPRESENTATION
Q_value_representation = rlVectorQValueFunction(neural_net,stateInfo,actionInfo);

%STEP 5 DEFINE EXPLORATION OPTIONS
explorationOptions = rl.option.EpsilonGreedyExploration(...
    'Epsilon', 1, ...
    'EpsilonDecay', 0.0001);

%STEP 6 DEFINE DQN AGENT OPTIONS
agentOpts = rlDQNAgentOptions(...
    'EpsilonGreedyExploration', explorationOptions, ...
    'TargetUpdateFrequency', 5, ...
    'ExperienceBufferLength', 10000, ...
    'DiscountFactor', 0.99, ...
    'MiniBatchSize', 128, ...
    'SampleTime', 1);

%STEP 7 CREATE DQN AGENT
agent = rlDQNAgent(Q_value_representation, agentOpts);

%STEP 18 CREATE THE ENVIRONMENT
environment = rlFunctionEnv(stateInfo,actionInfo,@stepFunction,@ResetFcn);

%STEP 19 DEFINE TRAINING OPTIONS
% Define Training Options
trainOpts = rlTrainingOptions(...
    'MaxEpisodes', 1000, ...
    'MaxStepsPerEpisode', 1100, ...
    'StopTrainingCriteria','AverageReward',...
    'StopTrainingValue', 0, ...
    'Verbose', false, ...
    'Plots', 'training-progress');
    %'StopTrainingCriteria', 'AverageReward', ...
    %'StopTrainingValue', 500, ...

%STEP 20 TRAIN THE AGENT
trainingStats = train(agent,environment,trainOpts);

%STEP 8 DEFINE STEP FUNCTION 
%DONE IN THE stepFunction.m folder

%STEP 17 DEFINE RESET FUNCTION
%DONE IN THE ResetFcn.m folder

%STEP 21 DEFINE THE REWARD CALCULATION FUNCTION
%DONE IN THE computeReward.m folder

%STEP 22 DEFINE EPISODE TERMINATION FUNCTION
%DONE IN THE end_of_episode_check.m function










