function plot_paths(map,startNode,goalNode,pathA,pathD,plotTitle)
%PLOT_PATHS Plot obstacles and paths. Map: 0=free, 1=obstacle.
    imagesc(~map);
    axis equal tight;
    set(gca,'YDir','normal','XTick',1:size(map,2),'YTick',1:size(map,1));
    grid on;
    xlabel('Column'); ylabel('Row');
    title(plotTitle);
    colormap(gca,[0.12 0.12 0.12; 0.95 0.95 0.95]);
    hold on;
    if ~isempty(pathD)
        plot(pathD(:,2),pathD(:,1),'-','LineWidth',1.8,'Color',[0.1 0.45 0.85]);
    end
    if ~isempty(pathA)
        plot(pathA(:,2),pathA(:,1),'-','LineWidth',2.2,'Color',[0.9 0.25 0.15]);
    end
    plot(startNode(2),startNode(1),'o','MarkerSize',9,'MarkerFaceColor',[0.1 0.7 0.2],'MarkerEdgeColor','k');
    plot(goalNode(2),goalNode(1),'p','MarkerSize',12,'MarkerFaceColor',[0.75 0.2 0.8],'MarkerEdgeColor','k');
    legend({'Dijkstra path','A* path','Start','Goal'},'Location','bestoutside');
    hold off;
end
