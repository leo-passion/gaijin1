function [subgoal, idx] = select_subgoal_los(x, path_xy, obstacles_xy, inflate_r)
% 选择路径上“从当前点到该点的连线不与障碍相交”的最远子目标
% x = [x y yaw v w] 或 [x y]
% path_xy: Kx2 全局路径点（整数或实数）
% obstacles_xy: Nx2 障碍栅格中心点（整数网格）
% inflate_r: 膨胀半径（栅格单位），例如 0.5~1.5
    if numel(x) >= 2, p = x(1:2); else, error('state x must contain [x y]'); end
    if isempty(path_xy), subgoal = p; idx = 1; return; end

    obs_infl = inflate_obstacles(obstacles_xy, inflate_r);
    idx = 1; subgoal = path_xy(1,:);
    for i = 1:size(path_xy,1)
        q = path_xy(i,:);
        if ~segment_collide_grid(p, q, obs_infl)
            subgoal = q; idx = i;
        else
            break; % 再远更可能被挡，提前停止
        end
    end
end