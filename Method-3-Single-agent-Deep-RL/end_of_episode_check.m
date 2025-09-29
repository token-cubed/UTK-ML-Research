function escapeFlag = end_of_episode_check(escapeFlag)
if escapeFlag == true
    traci.close();
    escapeFlag = true;
else 
    escapeFlag = false;
end
end