function coll = segment_collide_grid(p, q, obstacles_xy)
% 判断线段 p->q 是否与离散障碍集合相交（栅格粗判断）
    if isempty(obstacles_xy)
        coll = false; return;
    end
    L = norm(q - p);
    n = max(ceil(L*4), 10); % 细化采样
    t = linspace(0,1,n).';
    pts = p + (q - p).*t;
    grid_pts = round(pts);
    [~, ia] = intersect(grid_pts, obstacles_xy, 'rows');
    coll = ~isempty(ia);
end