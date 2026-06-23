clear,close all
clc

[tout, ~, stateout] = sim('attitudeDynamicsSimulation.slx');

fontsize = 12;

figure,
h = plot(tout, stateout(:,1:3), 'linewidth',2);
xlabel('$t$(s)','fontsize',fontsize+2,'interpreter','latex')
ylabel('Euler angle(deg)','fontsize',fontsize+3,'interpreter','latex')
legend('Rolling angle','Pitch angle','Yaw angle','fontsize',fontsize,'interpreter','latex')
grid on

figure,
plot(tout,stateout(:,4:6),'linewidth',2);
xlabel('$t$(s)','fontsize',fontsize+2,'interpreter','latex')
ylabel('$[\omega_{bo}]_b$(deg/s)','fontsize',fontsize+3,'interpreter','latex')
legend('$\omega_x$','$\omega_y$','$\omega_z$','fontsize',fontsize+3,'interpreter','latex')

grid on

