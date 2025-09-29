function reward = computeReward(collisionFlag, LoggedSignals, Action)

reward = 0;

if collisionFlag == true
    reward = reward - 200;
end

if ismember('EV', LoggedSignals.vehicles_in_simulation) && ismember('Ego', LoggedSignals.vehicles_in_simulation)
    if getLaneIndex('EV') == getLaneIndex('Ego') && LoggedSignals.state(1) == 1
        reward = reward - 5;
    end
end

if Action == 2 || Action == 3
    reward = reward - 1;
end

if ismember('EV', LoggedSignals.vehicles_in_simulation) && ismember('Ego', LoggedSignals.vehicles_in_simulation)
    if LoggedSignals.state(1) == 1 && getSpeed('Ego') > getSpeed('EV')
        reward = reward - 1;
    end
end
end