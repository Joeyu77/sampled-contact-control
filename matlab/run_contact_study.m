function results = run_contact_study(outdir)
% Rebuild the UR16e local-contact study with base MATLAB.
root = fileparts(mfilename('fullpath'));
if nargin==0, outdir=fullfile(root,'results'); end
if ~isfolder(outdir), mkdir(outdir); end
model = fullfile(root,'model','ur16e.urdf');
poses = deg2rad([-117.88 -102.83 -81.13 -176.84 -92.72 147.87; ...
    0 -90 90 -90 -90 0; 0 -75 30 -30 45 45]);
names = ["project_start","bent","raised"];
normal = [0;0;1];
mass = zeros(3,1);
for i=1:3
    [mass(i),J,~,points] = ur16eAxisModel(model,poses(i,:),normal);
    % Directional finite-difference check of the TCP Jacobian.
    dq = [1 -2 3 -1 1 2]*1e-6;
    [~,~,~,shifted] = ur16eAxisModel(model,poses(i,:)+dq,normal);
    assert(norm(shifted(:,end)-points(:,end)-J*dq')<1e-10);
end
dt = 0.008; b = 40; k = 200; servoHz = 12;
stiffness = [500 2000 8000 20000]; delays = 0:2;
modes = ["impedance","admittance"];
policies = ["fixed_2kg","pose_mass","fixed_max_mass"];
nrows = numel(mass)*numel(stiffness)*numel(delays)*numel(modes)*numel(policies);
rows = cell(nrows,10); n = 0;
for i=1:numel(mass)
    candidates = [2,mass(i),max(mass)];
    for ke=stiffness
        for d=delays
            for mode=modes
                for j=1:numel(policies)
                    md = candidates(j);
                    A = contactTransition(mode,mass(i),ke,d,md,b,k,dt,servoHz);
                    rho = max(abs(eig(A)));
                    n=n+1;
                    rows(n,:)={names(i),mass(i),mode,policies(j),md,ke,d*dt*1000,servoHz,rho,rho<1-1e-9};
                end
            end
        end
    end
end
results = cell2table(rows,'VariableNames',{'pose','mass_kg','mode','policy',...
    'target_kg','contact_N_m','delay_ms','servo_Hz','spectral_radius','stable'});
writetable(results,fullfile(outdir,'stability.csv'));
disp(groupsummary(results,{'mode','policy'},'sum','stable'));
disp(table(names',mass,'VariableNames',{'pose','apparent_mass_kg'}));

% Independent checks of the sampled dynamics and the force delay line.
A = contactTransition("impedance",3,0,0,2,b,k,dt,servoHz);
x = [0.01;-0.1]; a = (-k*x(1)-b*x(2))/2;
assert(norm(A*x-[x(1)+dt*x(2)+dt^2*a/2;x(2)+dt*a])<1e-12);
for d=0:2
    A = contactTransition("impedance",mass(1),8000,d,mass(1),b,k,dt,servoHz);
    B = contactTransition("impedance",mass(1),8000,0,mass(1),b,k,dt,servoHz);
    assert(abs(max(abs(eig(A)))-max(abs(eig(B))))<1e-10);
end

fig = figure('Visible','off','Color','white','Position',[50 50 1100 490]);
cleanup = onCleanup(@()close(fig)); %#ok<NASGU>
tiledlayout(1,2,'TileSpacing','compact');
for mode=modes
    nexttile; hold on;
    for j=1:numel(policies)
        sub = results(results.pose==names(1) & results.mode==mode & ...
            results.delay_ms==8 & results.policy==policies(j),:);
        plot(sub.contact_N_m,sub.spectral_radius,'-o','LineWidth',1.6,'DisplayName',policies(j));
    end
    yline(1,'k--','HandleVisibility','off'); set(gca,'XScale','log');
    grid on; xlabel('Contact stiffness (N/m)'); ylabel('Spectral radius');
    title(mode); legend('Interpreter','none','Location','best');
end
sgtitle('UR16e project start pose | 8 ms force delay | local contact stability');
exportgraphics(fig,fullfile(outdir,'stability.png'),'Resolution',150);

% Perturb a preloaded contact by 0.1 mm, with an initially steady force history.
% Export a short trajectory so even growing modes stay interpretable near equilibrium.
traces = table(); nt=26; t=(0:nt-1)'*dt;
for mode=modes
    for md=[2,mass(1)]
        ke=8000; d=1;
        A=contactTransition(mode,mass(1),ke,d,md,b,k,dt,servoHz);
        s=zeros(size(A,1),1); s(1)=0.0001; s(end)=-ke*s(1);
        pos=zeros(nt,1);
        for h=1:nt, pos(h)=s(1); s=A*s; end
        traces=[traces;table(repmat(mode,nt,1),repmat(md,nt,1),t,pos,-ke*pos,...
            'VariableNames',{'mode','target_kg','time_s','delta_x_m','delta_force_N'})]; %#ok<AGROW>
    end
end
writetable(traces,fullfile(outdir,'contact_transients.csv'));
studyDelayOrder(outdir,mass,names);
tuneDelayDamping(outdir,mass([1 3]));
end

function studyDelayOrder(outdir,mass,names)
% Same 4 fresh and 4 one-cycle-old readings per period. Physical time stamps
% never decrease. Store a one-step history in both transition matrices.
rows=cell(numel(mass)*2*200,6); n=0;
for i=1:numel(mass)
    for mode=["impedance","admittance"]
        for ke=250:250:50000
            A0=contactTransition(mode,mass(i),ke,0,2,40,200,.008,12,1);
            A1=contactTransition(mode,mass(i),ke,1,2,40,200,.008,12,1);
            alternating=max(abs(eig((A1*A0)^4)))^(1/8);
            clustered=max(abs(eig(A1^4*A0^4)))^(1/8);
            n=n+1;
            rows(n,:)={names(i),mode,ke,alternating,clustered,...
                (alternating<1)~=(clustered<1)};
        end
    end
end
T=cell2table(rows,'VariableNames',{'pose','mode','contact_N_m','rho_alternating',...
    'rho_clustered','opposite_stability'});
writetable(T,fullfile(outdir,'delay_order.csv'));
disp(groupsummary(T,{'pose','mode'},'sum','opposite_stability'));
end
