function test_joints(q, stp, T_base, L, R, ax)
% test_joints - 关节转动范围测试 (老师原版测试逻辑)
% 支持自定义基座位置(T_base) 和 保护空间站工作区(L, R)

    th1 = q(1); th2 = q(2); th3 = q(3); th4 = q(4);
    th5 = q(5); th6 = q(6); th7 = q(7);

    %% joint1
    for i=0:stp:180
       run_step(th1+i,th2,th3,th4,th5,th6,th7, 1, T_base, L, R, ax);
    end
    for i=180:-stp:0
        if i==0
          run_step(th1+i,th2,th3,th4,th5,th6,th7, 0, T_base, L, R, ax);
        else
          run_step(th1+i,th2,th3,th4,th5,th6,th7, 1, T_base, L, R, ax);
        end
    end
    
    %% joint2
    for i=0:stp:180
       run_step(th1,th2+i,th3,th4,th5,th6,th7, 1, T_base, L, R, ax);
    end
    for i=180:-stp:0
        if i==0
          run_step(th1,th2+i,th3,th4,th5,th6,th7, 0, T_base, L, R, ax);
        else
          run_step(th1,th2+i,th3,th4,th5,th6,th7, 1, T_base, L, R, ax);
        end
    end
    
    %% joint3
    for i=0:stp:180
      run_step(th1,th2,th3+i,th4,th5,th6,th7, 1, T_base, L, R, ax);
    end
    for i=180:-stp:0
        if i==0
          run_step(th1,th2,th3+i,th4,th5,th6,th7, 0, T_base, L, R, ax);
        else
          run_step(th1,th2,th3+i,th4,th5,th6,th7, 1, T_base, L, R, ax);
        end 
    end
    
    %% 关节4: 移动副 (Prismatic Joint)
    for i=0:50:1400
      run_step(th1,th2,th3,th4+i,th5,th6,th7, 1, T_base, L, R, ax);
    end
    for i=1400:-50:0
        if i==0
          run_step(th1,th2,th3,th4+i,th5,th6,th7, 0, T_base, L, R, ax);
        else
          run_step(th1,th2,th3,th4+i,th5,th6,th7, 1, T_base, L, R, ax);
        end 
    end
    
    %% 关节5
    for i=0:stp:180
      run_step(th1,th2,th3,th4,th5+i,th6,th7, 1, T_base, L, R, ax);
    end
    for i=180:-stp:0
        if i==0
          run_step(th1,th2,th3,th4,th5+i,th6,th7, 0, T_base, L, R, ax);
        else
          run_step(th1,th2,th3,th4,th5+i,th6,th7, 1, T_base, L, R, ax);
        end 
    end
    
    %% 关节6
    for i=0:stp:180
      run_step(th1,th2,th3,th4,th5,th6+i,th7, 1, T_base, L, R, ax);
    end
    for i=180:-stp:0
        if i==0
          run_step(th1,th2,th3,th4,th5,th6+i,th7, 0, T_base, L, R, ax);
        else
          run_step(th1,th2,th3,th4,th5,th6+i,th7, 1, T_base, L, R, ax);
        end
    end
    
    %% 关节7
    for i=0:stp:180
      run_step(th1,th2,th3,th4,th5,th6,th7+i, 1, T_base, L, R, ax);
    end
    for i=180:-stp:0
        if i==0
          run_step(th1,th2,th3,th4,th5,th6,th7+i, 0, T_base, L, R, ax);
        else
          run_step(th1,th2,th3,th4,th5,th6,th7+i, 1, T_base, L, R, ax);
        end
    end
end

%% ================== 核心防误擦除与偏移应用函数 ==================
function run_step(t1, t2, t3, t4, t5, t6, t7, fcla, T_base, L, R, ax)
    % 1. 我们自己接管画板清空与背景重绘
    if fcla == 1
        cla(ax);                    % 清空上一帧
        hold(ax, 'on');             
        draw_workspace(L, R, ax);   % 立刻画上大圆柱体背景
    end
    
    % 2. 组合当前角度为 q 数组
    q_current = [t1, t2, t3, t4, t5, t6, t7];
    
    % 3. 调用修好的 draw_robot，传入 T_base 保证位置正确
    % 注意：传 0 (false) 强制剥夺它的清屏权限，让它只能叠在圆柱体上面画
    draw_robot(q_current, T_base, ax, false);
    
    % 4. 强制刷新界面产生动画
    drawnow;
end