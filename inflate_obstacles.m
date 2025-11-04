function obs_out = inflate_obstacles(obstacles_xy, r)
% 简单整数栅格膨胀：对每个障碍点在 Chebyshev 邻域膨胀 r
    if isempty(obstacles_xy) || r <= 0
        obs_out = obstacles_xy; return;
    end
    r = round(r);
    S = -r:r;
    disk = [];
    for dx = S
        for dy = S
            if max(abs([dx dy])) <= r
                disk = [disk; dx dy]; %#ok<AGROW>
            end
        end
    end
    obs_out = [];
    for i = 1:size(obstacles_xy,1)
        obs_out = [obs_out; obstacles_xy(i,:) + disk]; %#ok<AGROW>
    end
    obs_out = unique(obs_out, 'rows');
end