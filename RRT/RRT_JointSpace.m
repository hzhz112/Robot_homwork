function path = RRT_JointSpace(q_start, q_goal, q_min, q_max, obstacles, base_pos)
    % 纯粹在关节空间中寻路，去掉了物理空间的干涉检查
    MaxIter = 15000;          
    StepSizeNorm = 0.02;     
    GoalToleranceNorm = 0.05;
    GoalBias = 0.1; % 提高向目标采样的概率，因为没有障碍物，直接拉直线往往可行        
    dim = length(q_start);
    % 圆柱体工作空间参数
    cyl_L = 4000; 
    cyl_R = 1000;

    % 归一化匿名函数：平衡角度(度)与移动副(mm)的权重差异
    normalize = @(q) (q - q_min) ./ (q_max - q_min);
    denormalize = @(q_n) q_min + q_n .* (q_max - q_min);
    
    q_start_n = normalize(q_start);
    q_goal_n  = normalize(q_goal);
    
    tree_nodes_n = zeros(MaxIter, dim);
    tree_nodes_n(1, :) = q_start_n;
    parent_idx = zeros(MaxIter, 1); 
    node_count = 1;                 
    path = []; 
    
    for iter = 1:MaxIter
        % 1. 撒点
        if rand() < GoalBias
            q_rand_n = q_goal_n;
        else
            q_rand_n = rand(1, dim); 
        end
        
        % 2. 找最近节点
        diff = tree_nodes_n(1:node_count, :) - q_rand_n;
        distances = sum(diff.^2, 2); 
        [~, nearest_id] = min(distances);
        q_near_n = tree_nodes_n(nearest_id, :);
        
        % 3. 生长一步
        dir = q_rand_n - q_near_n;
        dist = norm(dir);
        if dist > StepSizeNorm
            q_new_n = q_near_n + (dir / dist) * StepSizeNorm;
        else
            q_new_n = q_rand_n;
        end

        % ==========================================
        % 【新增：物理空间碰撞检测】
        % 只有在空间中合法的点，才允许加入树中
        % ==========================================
        q_new = denormalize(q_new_n); % 还原为真实关节角

        if ~is_collision_free(q_new, obstacles, cyl_L, cyl_R, base_pos)
            continue; % 如果发生碰撞，直接抛弃这个点，进入下一次撒点
        end

        % 4. 加入树中
        node_count = node_count + 1;
        tree_nodes_n(node_count, :) = q_new_n;
        parent_idx(node_count) = nearest_id;
        
        % 5. 检查是否到达终点附近
        if norm(q_new_n - q_goal_n) < GoalToleranceNorm
            % 把真正的目标点也连入树中
            node_count = node_count + 1;
            tree_nodes_n(node_count, :) = q_goal_n;
            parent_idx(node_count) = node_count - 1;
            
            fprintf('  [RRT] 找到路径！总共生成节点数: %d\n', node_count);
            
            % 6. 回溯路径
            curr_id = node_count;
            path_n = [];
            while curr_id > 0
                path_n = [tree_nodes_n(curr_id, :); path_n]; %#ok<AGROW>
                curr_id = parent_idx(curr_id);
            end
            
            % 将路径还原为真实物理量纲
            path = zeros(size(path_n));
            for i = 1:size(path_n, 1)
                path(i, :) = denormalize(path_n(i, :));
            end
            return; 
        end
    end
    fprintf('  [RRT] 达到最大迭代次数，规划失败。\n');
end