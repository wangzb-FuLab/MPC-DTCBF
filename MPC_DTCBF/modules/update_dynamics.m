function [pos_new, vel_new] = update_dynamics(pos, vel, u, params)
    acc = [u(1)/params.m, u(2)/params.m, u(3)/params.m - params.g];
    vel_new = vel + acc * params.dt;
    pos_new = pos + vel * params.dt + 0.5 * acc * params.dt^2;
end
