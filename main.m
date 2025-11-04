% 动态显示DWA规划过程（DWA_ct_dong + LOS锚点 + 未知障碍重规划 + 参数热修）
clc; clear; close all;

%% 参数设置
m = 21; n = 21;
start_node = [2, 3];      % 起点 [x, y]
target_node = [18, 18];   % 终点 [x, y]

% 静态障碍（全局已知，网格整数坐标）
obs = [6,5; 4,2; 4,3; 4,4; 7,6; 6,6; 8,4; 8,3; 8,2; 4,1; 8,1;3,19;4,19;3,18;4,18;3,17;4,17;3,16;4,16;3,13;3,12;3,11;4,14;4,13;4,12;4,11;5,14;5,13;5,12;5,11;6,13;6,12;6,11; ...
       9,19;9,18;9,17;9,16;9,15;9,14;12,19;12,18;12,17;12,16;12,15;12,14;12,13;12,12;13,19;13,18;13,17;13,16;13,15;13,14;13,13;13,12;16,16;16,15;16,14;16,13;16,12;17,16;17,15;17,14; ...
       17,13;17,12;11,9;11,8;11,7;12,9;12,8;12,7;13,9;13,8;13,7;14,9;14,8;14,7;15,9;15,8;15,7;16,9;16,8;16,7];

%% 地图（仅用于全局 JPS+A*）
map = zeros(m, n);
for i = 1:size(obs,1)
    x = obs(i,1); y = obs(i,2);
    if x >= 1 && x <= n && y >= 1 && y <= m
        map(y, x) = 1;
    end
end
density = calcObstacleDensity(map);

%% 初次全局路径（JPS/A*混合）
start_rc = [start_node(2), start_node(1)]; % (row=y, col=x)
goal_rc  = [target_node(2), target_node(1)];
[path_jps, ~] = hybridAStarJPS(map, density, start_rc, goal_rc);
if isempty(path_jps), error('JPS/A*未找到路径！'); end
display_path = [path_jps(:,2), path_jps(:,1)]; % 转回 (x,y)

%% 准备传给 DWA 的输入
Area_MAX   = [n, m];                   % 区域边界 [MAX_X, MAX_Y]
Obs_Closed = unique(obs, 'rows');      % 静态障碍（全局已知，网格整数坐标）
Goal       = target_node;              % 终点（用于显示）
Start0     = start_node;               % 起点（用于显示）

% ============ 固定未知障碍（仅本地DWA知道，初次全局未知） ============
% 方式一：手工指定（如不需要可置为空 []）
unknown_fixed_obs_manual = [
    % 示例：在(10,11)、(8,9)、(15,13)放置未知障碍（可按需修改/留空）
    10 11
    8   9
    15 13
];
% 方式二：随机生成 k 个未知障碍（避开已知障碍、起终点和全局路径）
k_unknown = 6;
if isempty(unknown_fixed_obs_manual)
    Obs_d_j = generateUnknownFixedObs( ...
        k_unknown, [n m], Obs_Closed, round(display_path), start_node, target_node);
else
    Obs_d_j = unique(round(unknown_fixed_obs_manual), 'rows');
end

% 把未知障碍加入全局地图并重规划（避免全局路径把局部引进死胡同）
map2 = map;
for i = 1:size(Obs_d_j,1)
    y = Obs_d_j(i,2); x = Obs_d_j(i,1);
    if x>=1 && x<=n && y>=1 && y<=m, map2(y,x) = 1; end
end
density2 = calcObstacleDensity(map2);
[path_jps2, ~] = hybridAStarJPS(map2, density2, start_rc, goal_rc);
if ~isempty(path_jps2)
    display_path = [path_jps2(:,2), path_jps2(:,1)];
else
    warning('重规划失败，沿旧路径继续。');
end

% 基于 LOS 的“可见子目标”锚点路径（避免被 U 型口吸入）
inflate_r = 1.0; % 栅格膨胀半径，越大越保守
anchor = [];
cur = Start0(1:2);
rem = round(display_path);
obs_all = unique([Obs_Closed; Obs_d_j], 'rows'); % 全部障碍用于可见性判断
while ~isempty(rem)
    [sg, idx] = select_subgoal_los(cur, rem, obs_all, inflate_r);
    anchor = [anchor; sg];
    cur = sg;
    rem = rem(idx+1:end,:);
    if isempty(rem), break; end
end
if isempty(anchor), anchor = round(display_path); end

% 供 DWA 使用的路径
path_node  = anchor;
Line_path  = anchor;

% 避免 Obs_dong 为空的兜底（放视野外）
Obs_dong   = [n+5, m+5];

%% 初始朝向（与 A-DWA 一致：朝向目标）
rpos = Goal - Start0; % [dx dy]
angle_node = sign(rpos(2)) * acos(dot(rpos, [1, 0]) / max(1e-9, norm(rpos, 2))); % 弧度

%% 运动学与评价参数（热修：更保守，降低进死胡同概率）
% Kinematic = [v_max, w_max, a_lin, a_ang, v_res, w_res]（SI）
if exist('toRadian','file') ~= 2, toRadian = @(deg) deg*pi/180; end
Kinematic = [...
    2.0, ...             % 最高线速度 m/s
    toRadian(20.0), ...  % 最高角速度 rad/s
    0.2, ...             % 线加速度 m/s^2
    toRadian(50.0), ...  % 角加速度 rad/s^2
    0.01, ...            % 线速度分辨率 m/s
    toRadian(1) ...      % 角速度分辨率 rad/s
];
% evalParam = [heading, dist, velocity, predictDT]
% 更重视与障碍间隙与远期可行性，弱化直指目标
evalParam = [0.03, 0.40, 0.15, 5.0];

%% 执行 DWA（轨迹为 [x, y, yaw, v, w] 按时间累积）
dwa_traj_full = DWA_ct_dong(Obs_Closed, Obs_dong, Obs_d_j, Area_MAX, Goal, Line_path, path_node, Start0, angle_node, Kinematic, evalParam);

%% 可视化与统计（简化版）
figure; hold on; axis equal; grid on;
axis([1 n+1 1 m+1]); set(gca,'xtick',1:1:n+1,'ytick',1:1:m+1,'GridLineStyle','-','xGrid','on','yGrid','on');
% 障碍
for i = 1:size(Obs_Closed,1)
    x_obs=Obs_Closed(i,1); y_obs=Obs_Closed(i,2);
    fill([x_obs,x_obs+1,x_obs+1,x_obs],[y_obs,y_obs,y_obs+1,y_obs+1],'k'); hold on;
end
% 未知障碍（灰）
for i = 1:size(Obs_d_j,1)
    x_do=Obs_d_j(i,1); y_do=Obs_d_j(i,2);
    fill([x_do,x_do+1,x_do+1,x_do],[y_do,y_do,y_do+1,y_do+1],[0.8 0.8 0.8]);
end
plot(Line_path(:,1)+.5, Line_path(:,2)+.5,'b:','linewidth',1.5);
plot(Start0(1)+.5, Start0(2)+.5,'b^');
plot(Goal(1)+.5, Goal(2)+.5,'bo');
if ~isempty(dwa_traj_full)
    plot(dwa_traj_full(:,1)+.5, dwa_traj_full(:,2)+.5,'b','linewidth',2);
end
title('DWA_{ct\_dong} with LOS anchors and replanning');

% 统计
fprintf('固定未知障碍物数量: %d\n', size(Obs_d_j,1));
fprintf('JPS路径长度: %.4f\n', calculatePathLength(round(display_path)));
if ~isempty(dwa_traj_full)
    fprintf('DWA轨迹长度: %.4f\n', calculatePathLength(dwa_traj_full(:,1:2)));
    fprintf('DWA到终点距离: %.4f\n', norm(dwa_traj_full(end,1:2) - target_node));
end

%% ======================== 改进JPS核心函数（含签名修复） ========================
function [path, cost] = hybridAStarJPS(map, density, start, goal)
    OPEN = struct('nodes', [], 'costs', []);
    CLOSED = [];
    start_g = 0; start_h = heuristic(start, goal); start_f = start_g + start_h;
    start_node = [start(1), start(2), start_g, start_h, start_f, start(1), start(2)];
    OPEN = pqInsert(OPEN, start_node);
    found = false;
    while ~isempty(OPEN.nodes)
        [current, OPEN] = pqPop(OPEN);
        CLOSED = [CLOSED; current];
        if isequal(current(1:2), goal)
            found = true; break;
        end
        current_y = current(1); current_x = current(2);
        if density(current_y, current_x) > 0.2
            children = astarExpand(current, map);
            steps = ones(size(children,1),1); % 基本步长占位
        else
            [children, steps] = jpsExpand(current, map, goal); % 签名修复：传入 goal
        end
        for i = 1:size(children,1)
            child_pos = children(i,:);
            cy = child_pos(1); cx = child_pos(2);
            if ~isValidPos(child_pos, size(map)) || map(cy, cx) == 1, continue; end
            if density(current_y, current_x) > 0.2
                new_g = current(3) + calculateMoveCost(current(1:2), child_pos);
            else
                new_g = current(3) + steps(i);
            end
            new_h = heuristic(child_pos, goal);
            k = 1 + 2 * density(cy, cx)^2;
            new_f = new_g + k * new_h;
            child_node = [cy, cx, new_g, new_h, new_f, current(1), current(2)];
            [inOPEN, open_idx] = isMember(child_pos, OPEN.nodes(:,1:2));
            [inCLOSED, ~] = isMember(child_pos, CLOSED(:,1:2));
            if ~inCLOSED
                if inOPEN
                    if new_f < OPEN.costs(open_idx)
                        OPEN.nodes(open_idx,:) = child_node;
                        OPEN.costs(open_idx) = new_f;
                    end
                else
                    OPEN = pqInsert(OPEN, child_node);
                end
            end
        end
    end
    if found
        path = backtracePath(CLOSED, start, goal);
        cost = current(3);
    else
        path = []; cost = inf;
    end
end

function [children, steps] = jpsExpand(node, map, goal)
    children = []; steps = [];
    directions = [-1,-1; -1,0; -1,1; 0,-1; 0,1; 1,-1; 1,0; 1,1];
    for d = 1:size(directions,1)
        dir = directions(d,:);
        [jp, found, step_cost] = jump(node, dir, goal, map);
        if found
            children = [children; jp(1:2)];
            steps = [steps; step_cost];
        end
    end
end

function [jp, found, step_cost] = jump(current, dir, goal, map)
    jp = []; found = false; step_cost = 0;
    current_pos = current(1:2); next_pos = current_pos; mapSize = size(map);
    total_cost = 0;
    while true
        next_pos = next_pos + dir;
        step_cost = calculateMoveCost(next_pos - dir, next_pos);
        total_cost = total_cost + step_cost;
        if ~isValidPos(next_pos, mapSize) || map(next_pos(1), next_pos(2)) == 1, return; end
        if isequal(next_pos, goal)
            jp = next_pos; found = true; step_cost = total_cost; return;
        end
        if hasForcedNeighbor(next_pos, dir, map)
            jp = next_pos; found = true; step_cost = total_cost; return;
        end
        target_dir = goal - current_pos;
        if dot(dir, target_dir) < 0 && norm(target_dir) > 3, return; end
        if dir(1) ~= 0 && dir(2) ~= 0
            [hjp, hfound, ~] = jump(current, [0, dir(2)], goal, map); %#ok<ASGLU>
            [vjp, vfound, ~] = jump(current, [dir(1), 0], goal, map); %#ok<ASGLU>
            if hfound || vfound
                jp = next_pos; found = true; step_cost = total_cost; return;
            end
        end
    end
end

function flag = hasForcedNeighbor(pos, dir, map)
    flag = false; y = pos(1); x = pos(2); mapSize = size(map);
    dy = dir(1); dx = dir(2);
    isHorizontal = (dy == 0); isVertical = (dx == 0);
    if isHorizontal
        for side_dy = [-1,1]
            side_pos = [y+side_dy, x]; front_pos = [y+side_dy, x+dx];
            if isValidPos(side_pos,mapSize) && map(side_pos(1),side_pos(2))==1
                if isValidPos(front_pos,mapSize) && map(front_pos(1),front_pos(2))==0, flag=true; return; end
            end
        end
    elseif isVertical
        for side_dx = [-1,1]
            side_pos = [y, x+side_dx]; front_pos = [y+dy, x+side_dx];
            if isValidPos(side_pos,mapSize) && map(side_pos(1),side_pos(2))==1
                if isValidPos(front_pos,mapSize) && map(front_pos(1),front_pos(2))==0, flag=true; return; end
            end
        end
    else
        check_pos1 = [y, x+dx]; check_pos2 = [y+dy, x];
        if (isValidPos(check_pos1,mapSize) && map(check_pos1(1),check_pos1(2))==0) || ...
           (isValidPos(check_pos2,mapSize) && map(check_pos2(1),check_pos2(2))==0)
            flag = true;
        end
    end
end

function children = astarExpand(node, map)
    [m, n] = size(map);
    directions = [-1,-1; -1,0; -1,1; 0,-1; 0,1; 1,-1; 1,0; 1,1];
    children = [];
    cy = node(1); cx = node(2);
    for d = 1:8
        ny = cy + directions(d,1); nx = cx + directions(d,2);
        if nx < 1 || nx > n || ny < 1 || ny > m, continue; end
        if map(ny, nx) == 1, continue; end
        if sum(abs(directions(d,:))) == 2
            if map(cy, nx) == 1 && map(ny, cx) == 1, continue; end
        end
        children = [children; ny, nx];
    end
end

function cost = calculateMoveCost(pos1, pos2)
    dy = abs(pos1(1) - pos2(1)); dx = abs(pos1(2) - pos2(2));
    if dy == 1 && dx == 1, cost = sqrt(2); else cost = 1; end
end

function h = heuristic(a, b)
    dx = abs(a(2) - b(2)); dy = abs(a(1) - b(1));
    h = (dx + dy) + (sqrt(2) - 2) * min(dx, dy);
end

function path = backtracePath(CLOSED, start, goal)
    path = []; current = findNode(CLOSED, goal);
    if isempty(current), return; end
    while true
        path = [current(1:2); path];
        if isequal(current(1:2), start), break; end
        current = findNode(CLOSED, current(6:7));
        if isempty(current), break; end
    end
end

function node = findNode(list, pos)
    idx = find(all(list(:,1:2) == pos, 2), 1);
    if isempty(idx), node = []; else node = list(idx,:); end
end

function [inList, idx] = isMember(pos, list)
    idx = find(all(list(:,1:2) == pos, 2), 1);
    inList = ~isempty(idx);
end

function pq = pqInsert(pq, node)
    pq.nodes = [pq.nodes; node]; pq.costs = [pq.costs; node(5)];
end

function [node, pq] = pqPop(pq)
    [~, idx] = min(pq.costs);
    node = pq.nodes(idx, :);
    pq.nodes(idx, :) = []; pq.costs(idx) = [];
end

function valid = isValidPos(pos, mapSize)
    valid = (pos(1) >= 1) && (pos(1) <= mapSize(1)) && (pos(2) >= 1) && (pos(2) <= mapSize(2));
end

function cost = calculatePathLength(path)
    cost = 0;
    for i = 1:size(path,1)-1
        cost = cost + norm(path(i,:) - path(i+1,:));
    end
end

function density = calcObstacleDensity(map)
    kernel = ones(5, 5); kernel(3, 3) = 0;
    total_weight = sum(kernel(:));
    density = conv2(double(map), kernel, 'same') / max(1,total_weight);
    density(map == 1) = NaN; % 障碍处不参与
end

% ============ 随机生成固定未知障碍 ============
function unknown = generateUnknownFixedObs(k, gridSize, occupied, path_nodes, start_xy, goal_xy)
    n = gridSize(1); m = gridSize(2);
    forbid = unique([occupied; path_nodes; start_xy; goal_xy], 'rows');
    unknown = zeros(0,2);
    max_trials = 10000; trials = 0;
    while size(unknown,1) < k && trials < max_trials
        trials = trials + 1;
        p = [randi([1 n],1,1), randi([1 m],1,1)];
        if ~ismember(p, forbid, 'rows') && ~ismember(p, unknown, 'rows')
            unknown = [unknown; p];
        end
    end
    if size(unknown,1) < k
        warning('仅生成了 %d/%d 个未知障碍（可调大 max_trials 或减少 k）。', size(unknown,1), k);
    end
end