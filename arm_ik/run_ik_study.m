function run_ik_study(mode,exampleIndex)
% UR5e inverse kinematics study
% run_ik_study : full experiment and figures; run_ik_study('check') : numerical checks.
% run_ik_study('demo',12) : load saved data and solve one target for display.
% Nominal DH: https://www.universal-robots.com/br/developer/hardware-and-motion/robot-motion-dh-parameters/
if nargin<1,mode='full';end
if nargin<2,exampleIndex=12;end
restoredefaultpath;cd(fileparts(mfilename('fullpath')));
if strcmp(mode,'figures'),load('experiment.mat','S');makefigures(S);return;end
if strcmp(mode,'demo'),load('experiment.mat','S');demo_target(S,exampleIndex);return;end
C=struct('a',[0 -.425 -.3922 0 0 0],'d',[.1625 0 0 .1333 .0997 .0996],'alpha',[pi/2 0 0 pi/2 -pi/2 0],'L',.5,'maxIter',150,'maxStep',.35,'pTol',1e-4,'rTol',1e-3,'qHome',[0 -pi/2 pi/2 -pi/2 -pi/2 0]');
checks=check_math(C);disp(checks);if strcmp(mode,'check'),return;end
% Independent random streams for library, validation and test data.
tt=tic;B=dataset(10000,false,20261120,C);buildSeconds=toc(tt);
V1=dataset(80,false,20261121,C);V2=dataset(80,true,20261122,C);V=joinsets(V1,V2);
T1=dataset(300,false,20261123,C);T2=dataset(300,true,20261124,C);T=joinsets(T1,T2);
assert(isempty(intersect(B.Q,T.Q,'rows')));assert(isempty(intersect(B.Q,V.Q,'rows')));
% Tune damping with the fixed home start; success count first, then penalized work.
lambdas=[.001 .01 .05 .1];tuning=[];
for lam=lambdas
 z=runbatch(V,B,C,2,lam,1,10000);tuning=[tuning;lam,sum(z(:,1)),mean(z(:,2)+C.maxIter*(1-z(:,1)))]; %#ok<AGROW>
 fprintf('Validation damping %.4f success %d/%d\n',lam,sum(z(:,1)),size(z,1));
end
[~,ix]=sortrows([-tuning(:,2),tuning(:,3)],[1 2]);lambda=tuning(ix(1),1);
betas=[.1 .3 1 3];distanceTuning=[];
for beta=betas
 z=runbatch(V,B,C,4,lambda,beta,10000);distanceTuning=[distanceTuning;beta,sum(z(:,1)),mean(z(:,2)+C.maxIter*(1-z(:,1)))]; %#ok<AGROW>
 fprintf('Validation beta %.2f success %d/%d\n',beta,sum(z(:,1)),size(z,1));
end
[~,ix]=sortrows([-distanceTuning(:,2),distanceTuning(:,3)],[1 2]);beta=distanceTuning(ix(1),1);
configs=[1 0;2 0;3 10000;4 500;4 2000;4 10000];names={'PI-home','DLS-home','NN-only-10000','NN-DLS-500','NN-DLS-2000','NN-DLS-10000'};
R=cell(6,1);for m=1:6,R{m}=runbatch(T,B,C,configs(m,1),lambda,beta,configs(m,2));fprintf('%s: success %d/%d median updates %.1f\n',names{m},sum(R{m}(:,1)),600,median(R{m}(:,2)));end
S=struct('C',C,'checks',checks,'B',B,'V',V,'T',T,'lambda',lambda,'beta',beta,'dampingTuning',tuning,'distanceTuning',distanceTuning,'configs',configs,'names',{names},'results',{R},'buildSeconds',buildSeconds,'version',version);
save('experiment.mat','S','-v7');fid=fopen('results.json','w');fwrite(fid,jsonencode(S),'char');fclose(fid);
cols={'q1','q2','q3','q4','q5','q6','px','py','pz','r11','r21','r31','r12','r22','r32','r13','r23','r33','sigma_min','wrist_group'};
writetable(array2table([B.Q B.P B.R B.sigma B.group],'VariableNames',cols),'sample_library.csv');writetable(array2table([V.Q V.P V.R V.sigma V.group],'VariableNames',cols),'validation_targets.csv');writetable(array2table([T.Q T.P T.R T.sigma T.group],'VariableNames',cols),'test_targets.csv');
long=[];for m=1:6,long=[long;repmat(m,600,1),(1:600)',T.group,R{m}];end %#ok<AGROW>
writetable(array2table(long,'VariableNames',{'method','target','group','success','updates','position_m','orientation_rad','seconds','initial_position_m','initial_orientation_rad','stop_reason','fk_calls','joint_change_rad','solution_q1','solution_q2','solution_q3','solution_q4','solution_q5','solution_q6','nearest_index','retrieval_seconds'}),'individual_results.csv');disp('IK STUDY COMPLETE');
Method=string(names(:));Success=cellfun(@(z)sum(z(:,1)),R);
SuccessRate_percent=100*Success/size(T.Q,1);
MedianTime_ms=cellfun(@(z)median(z(:,5))*1000,R);
disp('完整实验结果：');disp(table(Method,Success,SuccessRate_percent,MedianTime_ms));
common=R{2}(:,1)==1 & R{6}(:,1)==1;
fprintf('共同成功目标：%d个；更新次数中位数：%.1f / %.1f。\n',sum(common),median(R{2}(common,2)),median(R{6}(common,2)));
makefigures(S);
fprintf('全部实验和绘图完成，结果保存在当前文件夹，图片保存在figures文件夹。\n');
end
function D=dataset(n,near,seed,C)
rng(seed,'twister');Q=zeros(n,6);for i=1:n
 q=-pi+2*pi*rand(1,6);while abs(sin(q(3)))<.2,q(3)=-pi+2*pi*rand;end
 if near,q(5)=.04*(rand-.5);else,while abs(sin(q(5)))<.2,q(5)=-pi+2*pi*rand;end,end;Q(i,:)=q;
end
P=zeros(n,3);R=zeros(n,9);s=zeros(n,1);for i=1:n,[H,J]=fk(Q(i,:)',C);P(i,:)=H(1:3,4)';R(i,:)=reshape(H(1:3,1:3),1,9);sv=svd([J(1:3,:)/C.L;J(4:6,:)]);s(i)=min(sv);end
D=struct('Q',Q,'P',P,'R',R,'sigma',s,'group',repmat(double(near),n,1),'seed',seed);
end
function D=joinsets(A,B)
D=struct('Q',[A.Q;B.Q],'P',[A.P;B.P],'R',[A.R;B.R],'sigma',[A.sigma;B.sigma],'group',[A.group;B.group],'seed',[A.seed B.seed]);
end
function Z=runbatch(D,B,C,kind,lambda,beta,n)
N=size(D.Q,1);Z=zeros(N,18);for i=1:N
 H=[reshape(D.R(i,:),3,3),D.P(i,:)';0 0 0 1];t0=tic;idx=0;retrieve=0;q0=C.qHome;
 if kind>=3,tr=tic;d=sum((B.P(1:n,:)-D.P(i,:)).^2,2)/C.L^2+beta*max(0,3-sum(B.R(1:n,:).*D.R(i,:),2));[~,idx]=min(d);q0=B.Q(idx,:)';retrieve=toc(tr);end
 if kind==3,[F,~]=fk(q0,C);[~,ep,er]=error6(F,H,C);z=[double(ep<C.pTol&&er<C.rTol),0,ep,er,0,ep,er,3,1,0,q0'];
 else,z=solveik(q0,H,C,kind==1,lambda);end
 z(5)=toc(t0);Z(i,:)=[z,idx,retrieve];
end
end
function [z,hist]=solveik(q,H,C,usePI,lambda)
q0=q;calls=0;stop=1;updates=0;[F,J]=fk(q,C);calls=calls+1;[e,ep,er]=error6(F,H,C);ep0=ep;er0=er;
collect=nargout>1;hist=[];if collect,hist=[0,ep,er,norm(e),min(svd([J(1:3,:)/C.L;J(4:6,:)])),q'];end
while updates<C.maxIter
 if ep<C.pTol&&er<C.rTol,stop=0;break;end
 A=[J(1:3,:)/C.L;J(4:6,:)];if usePI,step=pinv(A,1e-8)*e;else,step=A'*((A*A'+lambda^2*eye(6))\e);end
 step=step*min(1,C.maxStep/max(norm(step),eps));accepted=false;
 for b=0:11
 trial=atan2(sin(q+2^(-b)*step),cos(q+2^(-b)*step));[G,K]=fk(trial,C);calls=calls+1;[en,pn,rn]=error6(G,H,C);
 if norm(en)^2<norm(e)^2-1e-14,q=trial;F=G;J=K;e=en;ep=pn;er=rn;accepted=true;break;end
 end
 if ~accepted,stop=2;break;end;updates=updates+1;
 if collect,hist=[hist;updates,ep,er,norm(e),min(svd([J(1:3,:)/C.L;J(4:6,:)])),q'];end %#ok<AGROW>
end
ok=ep<C.pTol&&er<C.rTol;if ok,stop=0;end
change=norm(atan2(sin(q-q0),cos(q-q0)));z=[double(ok),updates,ep,er,0,ep0,er0,stop,calls,change,q'];
end
function [e,ep,er]=error6(F,H,C)
v=H(1:3,4)-F(1:3,4);w=logrot(H(1:3,1:3)*F(1:3,1:3)');ep=norm(v);er=norm(w);e=[v/C.L;w];
end
function [H,J]=fk(q,C)
H=eye(4);O=zeros(3,6);Z=O;for j=1:6
 O(:,j)=H(1:3,4);Z(:,j)=H(1:3,3);ct=cos(q(j));st=sin(q(j));ca=cos(C.alpha(j));sa=sin(C.alpha(j));a=C.a(j);d=C.d(j);
 A=[ct,-st*ca,st*sa,a*ct;st,ct*ca,-ct*sa,a*st;0,sa,ca,d;0 0 0 1];H=H*A;
end
J=zeros(6);for j=1:6,J(:,j)=[cross(Z(:,j),H(1:3,4)-O(:,j));Z(:,j)];end
end
function w=logrot(R)
theta=acos(max(-1,min(1,(trace(R)-1)/2)));v=[R(3,2)-R(2,3);R(1,3)-R(3,1);R(2,1)-R(1,2)];if theta<1e-7,w=.5*v;
elseif pi-theta<1e-5,[V,D]=eig(R);[~,k]=min(abs(diag(D)-1));axis=real(V(:,k));axis=axis/norm(axis);if dot(axis,v)<0,axis=-axis;end;w=theta*axis;
else,w=theta/(2*sin(theta))*v;end
end
function S=check_math(C)
rng(17);maxerr=0;rotErr=0;for i=1:12,q=-pi+2*pi*rand(6,1);[F,J]=fk(q,C);assert(norm(F(1:3,1:3)'*F(1:3,1:3)-eye(3),'fro')<1e-12);h=1e-6;for j=1:6,d=zeros(6,1);d(j)=h;P=fk(q+d,C);M=fk(q-d,C);num=[(P(1:3,4)-M(1:3,4))/(2*h);logrot(P(1:3,1:3)*M(1:3,1:3)')/(2*h)];maxerr=max(maxerr,norm(num-J(:,j)));end,end
axis=[1;2;3]/sqrt(14);K=[0 -axis(3) axis(2);axis(3) 0 -axis(1);-axis(2) axis(1) 0];for theta=[0 1e-8 .1 2 pi-1e-7],R=eye(3)+sin(theta)*K+(1-cos(theta))*K*K;rotErr=max(rotErr,norm(logrot(R)-theta*axis));end
assert(maxerr<1e-6&&rotErr<1e-6);H=fk(C.qHome,C);r=solveik(C.qHome,H,C,false,.01);assert(r(1)==1&&r(2)==0);S=struct('maxJacobianDifference',maxerr,'maxLogRotationDifference',rotErr,'identityTargetPassed',true);
end

function makefigures(S)
% Reuse frozen experiment; replay three specified cases without retuning.
C=S.C;B=S.B;T=S.T;R=S.results;g=T.group;
if ~isfolder(fullfile(pwd,'figures')),mkdir(fullfile(pwd,'figures'));end
set(groot,'defaultAxesFontName','Microsoft YaHei','defaultTextFontName','Microsoft YaHei','defaultAxesFontSize',10,'defaultLineLineWidth',1.5);
co=[.12 .36 .61;.81 .36 .16;.16 .55 .42;.55 .35 .65;.61 .48 .12];
% 1. Spatial coverage and geometric condition; exact empirical CDF, no toolbox.
f=canvas(17,6.5);tiledlayout(1,2,'Padding','compact','TileSpacing','compact');
nexttile;scatter(B.P(:,1),B.P(:,3),3,[.75 .78 .81],'filled');hold on;scatter(T.P(g==0,1),T.P(g==0,3),8,co(1,:),'filled');scatter(T.P(g==1,1),T.P(g==1,3),8,co(2,:),'filled');axis equal;grid on;xlabel('x / m');ylabel('z / m');title('(a) 工作空间投影');legend('样本库','普通目标','腕部目标','Location','southoutside','Orientation','horizontal','FontSize',8);
nexttile;hold on;for k=0:1,x=sort(T.sigma(g==k));stairs(x,(1:numel(x))/numel(x),'Color',co(k+1,:));end;set(gca,'XScale','log');ylim([0 1]);grid on;xlabel('加权雅可比最小奇异值');ylabel('累计比例');title('(b) 目标生成构型的局部条件');legend('普通组','腕部近奇异组','Location','southeast','FontSize',8);snap(f,'coverage');
% 2. Task success rates by group.
f=canvas(17,6);vals=zeros(5,2);ids=[1 2 4 5 6];for j=1:5,for k=0:1,vals(j,k+1)=100*mean(R{ids(j)}(g==k,1));end,end
b=bar(vals,'grouped');b(1).FaceColor=co(1,:);b(2).FaceColor=co(2,:);set(gca,'XTickLabel',{'PI','DLS','NN500','NN2000','NN10000'});ylabel('求解成功率 / %');ylim([0 105]);grid on;legend('普通目标','腕部近奇异目标','Location','southoutside','Orientation','horizontal');for k=1:2,text(b(k).XEndPoints,b(k).YEndPoints+1.5,compose('%.1f',vals(:,k)),'HorizontalAlignment','center','FontSize',8);end;snap(f,'success_groups');
% 3. Matched targets only: iteration and time CDF.
common=R{2}(:,1)==1 & R{6}(:,1)==1;assert(sum(common)==470);
f=canvas(17,6);tiledlayout(1,2,'Padding','compact','TileSpacing','compact');
for k=1:2,nexttile;hold on;for j=[2 6],v=R{j}(common,1+k);if k==2,v=R{j}(common,5)*1000;end;v=sort(v);stairs(v,(1:numel(v))/numel(v));end;grid on;ylabel('累计比例');if k==1,xlabel('接受更新次数');title('(a) 相同470个成功目标');else,xlabel('总耗时 / ms');set(gca,'XScale','log');title('(b) 含检索的总计算耗时');end;legend('固定初值DLS','NN-DLS 10000','Location','southeast','FontSize',8);end;snap(f,'paired_efficiency');
% 4. Library size tradeoff: linear scans versus numerical updates.
f=canvas(17,6);tiledlayout(1,2,'Padding','compact','TileSpacing','compact');ns=[500 2000 10000];p=zeros(1,3);r=p;tm=p;rt=p;up=p;for k=1:3,z=R{k+3};p(k)=median(z(:,6))*1000;r(k)=median(z(:,7))*180/pi;tm(k)=median(z(:,5))*1000;rt(k)=median(z(:,18))*1000;up(k)=median(z(:,2));end
nexttile;yyaxis left;semilogx(ns,p,'o-');ylabel('初始位置误差 / mm');yyaxis right;semilogx(ns,r,'s-');ylabel('初始姿态误差 / °');grid on;xlabel('样本库记录数');xticks(ns);title('(a) 粗构型预测误差中位数');
nexttile;semilogx(ns,tm,'o-',ns,rt,'s-');grid on;xlabel('样本库记录数');ylabel('计算耗时中位数 / ms');xticks(ns);legend('总求解时间','近邻检索时间','Location','northwest','FontSize',8);title('(b) 计算成本的权衡');snap(f,'library_tradeoff');
% Cases selected by predefined outcome conditions, lowest target index.
a=find(g==0 & common & R{2}(:,2)>=40 & R{6}(:,2)<=10,1);
b=find(g==1 & R{2}(:,1)==0 & R{6}(:,1)==1,1);
c=find(g==1 & R{2}(:,1)==1 & R{6}(:,1)==0,1);
assert(~isempty(a)&&~isempty(b)&&~isempty(c));chosen=[a b c];cases=struct([]);histories=cell(3,2);
for k=1:3,i=chosen(k);H=[reshape(T.R(i,:),3,3),T.P(i,:)';0 0 0 1];idx=R{6}(i,17);
 [z1,h1]=solveik(C.qHome,H,C,false,S.lambda);[z2,h2]=solveik(B.Q(idx,:)',H,C,false,S.lambda);
 for j=1:2,if j==1,z=z1;ref=R{2}(i,:);else,z=z2;ref=R{6}(i,:);end;assert(max(abs(z([1:4 6:16])-ref([1:4 6:16])))<1e-10);end
 histories{k,1}=h1;histories{k,2}=h2;
 currentCase=struct('target',i,'group',g(i),'libraryIndex',idx,'position',T.P(i,:),'rotation',reshape(T.R(i,:),3,3),'targetQ',T.Q(i,:),'initialQ',B.Q(idx,:),'dls',z1,'nn',z2,'dlsTrace',h1,'nnTrace',h2);
 if k==1,cases=currentCase;else,cases(k)=currentCase;end
end
% 5. Actual error histories; horizontal lines are task tolerances.
f=canvas(17,9);tiledlayout(2,3,'Padding','compact','TileSpacing','compact');
for row=1:2,for k=1:3,nexttile;hold on;for j=1:2,h=histories{k,j};v=h(:,row+1);if row==1,v=v*1000;else,v=v*180/pi;end;semilogy(h(:,1),max(v,1e-12),'-','Color',co(j,:));end;if row==1,yline(.1,'k:');ylabel('位置误差 / mm');title(sprintf('目标%d',chosen(k)));else,yline(C.rTol*180/pi,'k:');ylabel('姿态误差 / °');xlabel('接受更新次数');end;set(gca,'YScale','log');grid on;if row==1&&k==1,legend('固定初值DLS','NN-DLS 10000','达标阈值','Location','northeast','FontSize',7);end;end,end;snap(f,'case_convergence');
% 6. Geometric configurations for the common-success case.
f=canvas(17,7);tiledlayout(1,2,'Padding','compact','TileSpacing','compact');
for k=1:2,nexttile;hold on;d=cases(1);qtarget=d.targetQ;P=chain(qtarget,C);plot3(P(1,:),P(2,:),P(3,:),'k:','DisplayName','目标生成构型');if k==1,q0=C.qHome;qf=d.dls(11:16)';else,q0=d.initialQ';qf=d.nn(11:16)';end
 P=chain(q0,C);plot3(P(1,:),P(2,:),P(3,:),'o--','Color',co(1,:),'MarkerSize',3,'DisplayName','初始构型');P=chain(qf,C);plot3(P(1,:),P(2,:),P(3,:),'o-','Color',co(2,:),'MarkerSize',3,'DisplayName','收敛构型');plot3(d.position(1),d.position(2),d.position(3),'kp','MarkerSize',10,'MarkerFaceColor','y','DisplayName','目标位置');grid on;axis equal;view(38,23);xlim([-1 1]);ylim([-1 1]);zlim([-.6 1.1]);xlabel('x / m');ylabel('y / m');zlabel('z / m');if k==1,title('(a) 固定初值DLS');else,title('(b) 样本初值DLS');end;legend('Location','southoutside','FontSize',7,'NumColumns',2);end;snap(f,'case_configurations');
fid=fopen('case_results.json','w');fwrite(fid,jsonencode(cases),'char');fclose(fid);save('case_traces.mat','cases');fprintf('FIGURES COMPLETE: cases %d %d %d\n',chosen);
end
function f=canvas(w,h)
f=figure('Visible','on','Color','w','Units','centimeters','Position',[2 2 w h]);
end
function snap(f,n)
exportgraphics(f,fullfile(pwd,'figures',[n '.png']),'Resolution',240);
end
function P=chain(q,C)
H=eye(4);P=zeros(3,7);for j=1:6,c=cos(q(j));s=sin(q(j));ca=cos(C.alpha(j));sa=sin(C.alpha(j));a=C.a(j);d=C.d(j);H=H*[c,-s*ca,s*sa,a*c;s,c*ca,-c*sa,a*s;0,sa,ca,d;0 0 0 1];P(:,j+1)=H(1:3,4);end
end

function demo_target(S,i)
% Read saved sample tables; retain MAT precision for solver reproduction.
B=readtable('sample_library.csv');T=readtable('test_targets.csv');
assert(isscalar(i)&&i==fix(i)&&i>=1&&i<=height(T),'Target index out of range.');
C=S.C;H=[reshape(S.T.R(i,:),3,3),S.T.P(i,:)';0 0 0 1];
assert(max(abs(T{i,7:18}-[S.T.P(i,:),S.T.R(i,:)]))<1e-10);
d=sum((B{:,7:9}-S.T.P(i,:)).^2,2)/C.L^2+S.beta*max(0,3-sum(B{:,10:18}.*S.T.R(i,:),2));
[~,idx]=min(d);assert(max(abs(B{idx,1:6}-S.B.Q(idx,:)))<1e-10);
fprintf('\n数据表：样本库 %d 条、%d 列；测试集 %d 条。\n',height(B),width(B),height(T));
fprintf('目标 %d 的输入位置 / m：\n',i);disp(H(1:3,4)');
disp('目标输入姿态旋转矩阵：');disp(H(1:3,1:3));
fprintf('按加权位姿距离选中样本库第 %d 条记录。\n',idx);
disp('该条样本的六个关节角 / rad：');disp(B(idx,1:6));
disp('该条样本的末端位置 / m：');disp(B(idx,7:9));
disp('该条样本的旋转矩阵：');disp(reshape(B{idx,10:18},3,3));
[z1,~]=solveik(C.qHome,H,C,false,S.lambda);
[z2,h2]=solveik(S.B.Q(idx,:)',H,C,false,S.lambda);
cols=[1:4,11:16];assert(max(abs(z1(cols)-S.results{2}(i,cols)))<1e-9);
assert(idx==S.results{6}(i,17));assert(max(abs(z2(cols)-S.results{6}(i,cols)))<1e-9);
Method=["DLS-home";"NN-DLS-10000"];Success=logical([z1(1);z2(1)]);Updates=[z1(2);z2(2)];
PositionError_mm=[z1(3);z2(3)]*1000;OrientationError_deg=[z1(4);z2(4)]*180/pi;
disp('重新求解的结果：');disp(table(Method,Success,Updates,PositionError_mm,OrientationError_deg));
disp('两种方法的最终关节角 / rad：');
disp(array2table([z1(11:16);z2(11:16)],'VariableNames',{'q1','q2','q3','q4','q5','q6'},'RowNames',{'DLS_home','NN_DLS'}));
disp('近邻辅助方法的逐次位置与姿态误差：');
disp(array2table(h2(:,1:3).*[1 1000 180/pi],'VariableNames',{'Update','PositionError_mm','OrientationError_deg'}));
fprintf('DEMO COMPLETE: target %d, nearest sample %d, updates %d / %d.\n',i,idx,z1(2),z2(2));
end
