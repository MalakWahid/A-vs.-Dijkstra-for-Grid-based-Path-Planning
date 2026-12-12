%% A* vs. Dijkstra: Grid-Based Path Planning
% Self-contained experiment runner. No toolboxes required.
% Run this script from its folder.

clear; clc; close all;
rng(7);  % Reproducible scenario generation

fprintf('A* vs. Dijkstra - Grid-Based Path Planning\n');
fprintf('==========================================\n\n');

scenarios = make_scenarios();
numScenarios = numel(scenarios);
numRepeats = 5;

% Warm-up both algorithms to reduce first-call/JIT timing effects.
warmMap = scenarios(1).map;
astar(warmMap, scenarios(1).start, scenarios(1).goal);
dijkstra(warmMap, scenarios(1).start, scenarios(1).goal);

% Results columns:
% Scenario, Algorithm, Reachable, Runtime_s, PathLength, ExpandedNodes
results = cell(numScenarios * 2, 6);
row = 0;

for s = 1:numScenarios
    map = scenarios(s).map;
    startNode = scenarios(s).start;
    goalNode = scenarios(s).goal;

    fprintf('Scenario %d: %s (%d x %d)\n', s, scenarios(s).name, size(map,1), size(map,2));

    % Run each algorithm repeatedly. Path/counters from the final run are
    % deterministic; runtime is summarized by the median.
    timesA = zeros(numRepeats,1);
    timesD = zeros(numRepeats,1);

    for r = 1:numRepeats
        t = tic;
        [pathA, costA, expandedA] = astar(map, startNode, goalNode);
        timesA(r) = toc(t);

        t = tic;
        [pathD, costD, expandedD] = dijkstra(map, startNode, goalNode);
        timesD(r) = toc(t);
    end

    medianA = median(timesA);
    medianD = median(timesD);
    reachableA = ~isempty(pathA);
    reachableD = ~isempty(pathD);

    % Verify that both algorithms agree on reachability and optimal cost.
    if reachableA ~= reachableD
        warning('Reachability mismatch in scenario "%s".', scenarios(s).name);
    elseif reachableA && abs(costA - costD) > 1e-8
        warning('Optimal-cost mismatch in scenario "%s": A*=%.8f, Dijkstra=%.8f.', ...
            scenarios(s).name, costA, costD);
    end

    row = row + 1;
    results(row,:) = {scenarios(s).name, 'A*', reachableA, medianA, ...
        path_length(pathA), expandedA};
    row = row + 1;
    results(row,:) = {scenarios(s).name, 'Dijkstra', reachableD, medianD, ...
        path_length(pathD), expandedD};

    fprintf('  A*:        reachable=%d, time=%.6g s, length=%.4f, expanded=%d\n', ...
        reachableA, medianA, path_length(pathA), expandedA);
    fprintf('  Dijkstra:  reachable=%d, time=%.6g s, length=%.4f, expanded=%d\n\n', ...
        reachableD, medianD, path_length(pathD), expandedD);

    if s == 1
        exampleMap = map;
        exampleStart = startNode;
        exampleGoal = goalNode;
        examplePathA = pathA;
        examplePathD = pathD;
    end
end

% Export summary as a CSV file.
T = cell2table(results, 'VariableNames', ...
    {'Scenario','Algorithm','Reachable','Runtime_s','PathLength','ExpandedNodes'});
writetable(T, fullfile(pwd, 'results_summary.csv'));
fprintf('Saved results to results_summary.csv\n');

% Visualize all four scenarios.
for s = 1:numScenarios
    map = scenarios(s).map;
    startNode = scenarios(s).start;
    goalNode = scenarios(s).goal;

    [pathA, ~, ~] = astar(map, startNode, goalNode);
    [pathD, ~, ~] = dijkstra(map, startNode, goalNode);

    figure('Name', scenarios(s).name, 'Color', 'w');

    plot_paths(map, startNode, goalNode, pathA, pathD, ...
        ['Scenario: ' scenarios(s).name]);
end

% Compare runtime, path length, and expanded nodes across maps.
scenarioNames = {scenarios.name};
runtimeA = zeros(numScenarios,1); runtimeD = zeros(numScenarios,1);
lengthA = nan(numScenarios,1); lengthD = nan(numScenarios,1);
expandedAAll = zeros(numScenarios,1); expandedDAll = zeros(numScenarios,1);

for s = 1:numScenarios
    rowsA = strcmp(T.Scenario, scenarios(s).name) & strcmp(T.Algorithm, 'A*');
    rowsD = strcmp(T.Scenario, scenarios(s).name) & strcmp(T.Algorithm, 'Dijkstra');
    runtimeA(s) = T.Runtime_s(rowsA);
    runtimeD(s) = T.Runtime_s(rowsD);
    lengthA(s) = T.PathLength(rowsA);
    lengthD(s) = T.PathLength(rowsD);
    expandedAAll(s) = T.ExpandedNodes(rowsA);
    expandedDAll(s) = T.ExpandedNodes(rowsD);
end

figure('Name','Runtime comparison','Color','w');
bar([runtimeA runtimeD]);
set(gca,'XTick',1:numScenarios,'XTickLabel',scenarioNames);
xtickangle(20); ylabel('Median runtime (seconds)');
legend('A*','Dijkstra','Location','northwest');
title('Runtime comparison'); grid on;

figure('Name','Path length comparison','Color','w');
bar([lengthA lengthD]);
set(gca,'XTick',1:numScenarios,'XTickLabel',scenarioNames);
xtickangle(20); ylabel('Path length (grid units)');
legend('A*','Dijkstra','Location','northwest');
title('Path length comparison'); grid on;

figure('Name','Expanded nodes comparison','Color','w');
bar([expandedAAll expandedDAll]);
set(gca,'XTick',1:numScenarios,'XTickLabel',scenarioNames);
xtickangle(20); ylabel('Expanded nodes');
legend('A*','Dijkstra','Location','northwest');
title('Search effort comparison'); grid on;

fprintf('\nHow to interpret the results:\n');
fprintf('- A* often expands fewer nodes because its heuristic guides search toward the goal.\n');
fprintf('- Dijkstra may explore more of the map because it has no goal-directed heuristic.\n');
fprintf('- Path lengths should match when both find an optimal path under the same movement rules.\n');
fprintf('- Very small maps can show noisy runtime results; compare trends across scenarios.\n');
